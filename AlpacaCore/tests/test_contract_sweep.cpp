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

// Cross-driver contract sweep, tier 1 (issue #571): every driver the router can
// construct, disconnected, no fake. The registry is contract_sweep.h; each
// (driver, case) pair below is its own TEST_CASE so `ctest -N` lists it by name
// and a failure names the driver. Tier 2 (connected over a roster fake) is further
// down, one host per kFakeConnectableRoster row. Tier 3 (issue #1861, failure after
// start) runs over the tier-2 hosts of the camera, telescope, focuser, rotator and
// filter wheel types, one recipe per host.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/camera_driver.h>
#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/covercalibrator_driver.h>
#include <alpacacore/dome_driver.h>
#include <alpacacore/filterwheel_driver.h>
#include <alpacacore/focuser_driver.h>
#include <alpacacore/observingconditions_driver.h>
#include <alpacacore/rotator_driver.h>
#include <alpacacore/safetymonitor_driver.h>
#include <alpacacore/switch_driver.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <ctime>
#include <functional>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

#include "camera_disconnected_reads.h"
#include "camera_percent_cooler_checks.h"
#include "catch2_compat.h"
#include "connect_hold_gate.h"
#include "contract_sweep.h"
#include "driver_rig.h"
#include "fake_task_clock.h"

// Tier 2 hosts: the roster fakes, each under its vendor guard. Fakes over a pty or a loopback socket
// are POSIX only.
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#ifdef ALPACACORE_ENABLE_ZWO
#include <alpacacore/vendor/zwo/zwo_telescope_driver.h>

#include "fake_zwo_asiair_gpiod.h"
#include "fake_zwo_asiair_plus_ioctl.h"
#include "fake_zwo_caa_sdk.h"
#include "fake_zwo_eaf_sdk.h"
#include "fake_zwo_efw_sdk.h"
#include "fake_zwo_sdk.h"
#endif
#ifdef ALPACACORE_ENABLE_CELESTRON
#include <alpacacore/vendor/celestron/celestron_cgx_telescope_driver.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_switch_driver.h>
#include <alpacacore/vendor/celestron/celestron_focuser_driver.h>
#include <alpacacore/vendor/celestron/celestron_protocol_wrapper.h>
#include <alpacacore/vendor/celestron/celestron_telescope_driver.h>

#include "cgx_clock_cleanup.h"
#include "fake_celestron_aux_tcp_adapter.h"
#include "fake_celestron_cgx_mount.h"
#include "fake_celestron_dew_heater.h"
#include "fake_celestron_focuser.h"
#endif
#ifdef ALPACACORE_ENABLE_SYNSCAN
#include <alpacacore/vendor/synscan/synscan_protocol_wrapper.h>
#include <alpacacore/vendor/synscan/synscan_telescope_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_ONSTEP
#include <alpacacore/vendor/onstep/onstep_focuser_driver.h>
#include <alpacacore/vendor/onstep/onstep_protocol_wrapper.h>
#include <alpacacore/vendor/onstep/onstep_rotator_driver.h>
#include <alpacacore/vendor/onstep/onstep_switch_driver.h>
#include <alpacacore/vendor/onstep/onstep_telescope_driver.h>

#include "fake_onstep_scripted.h"
#endif
#ifdef ALPACACORE_ENABLE_BISQUE
#include <alpacacore/vendor/bisque/bisque_telescope_driver.h>

#include "fake_bisque_mount.h"
#endif
#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
#include <alpacacore/vendor/rainbowastro/rainbowastro_telescope_driver.h>

#include "fake_rainbowastro_mount.h"
#endif
#if defined(ALPACACORE_ENABLE_ZWO) || defined(ALPACACORE_ENABLE_CELESTRON) || defined(ALPACACORE_ENABLE_SYNSCAN) || \
    defined(ALPACACORE_ENABLE_ONSTEP) || defined(ALPACACORE_ENABLE_BISQUE)
#include "fake_mount_server.h"
#endif
#ifdef ALPACACORE_ENABLE_SKYWATCHER
#include <alpacacore/vendor/skywatcher/skywatcher_synlink_switch_driver.h>
#include <alpacacore/vendor/skywatcher/skywatcher_telescope_driver.h>

#include "fake_skywatcher_mount.h"
#include "fake_skywatcher_serial_board.h"
#include "fake_skywatcher_synlink_sysfs.h"
#endif
#ifdef ALPACACORE_ENABLE_IOPTRON
#include <alpacacore/vendor/ioptron/ioptron_ieaf_focuser_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_ifr_focuser_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_ifr_rotator_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_iguider_camera_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>

#include "fake_iguider_v4l2.h"
#include "fake_ioptron_ieaf.h"
#include "fake_ioptron_ifr.h"
#include "fake_ioptron_mount.h"
#include "locked_iguider_v4l2.h"
#endif
#ifdef ALPACACORE_ENABLE_GEMINI
#include <alpacacore/vendor/gemini/gemini_flatpanel_driver.h>
#include <alpacacore/vendor/gemini/gemini_focuser_driver.h>
#include <alpacacore/vendor/gemini/gemini_pdh_switch_driver.h>

#include "fake_gemini_flatpanel.h"
#include "fake_gemini_flatpanel_lite.h"
#include "fake_gemini_flatpanel_rev2.h"
#include "fake_gemini_focuser.h"
#include "fake_gemini_pdh.h"
#endif
#ifdef ALPACACORE_ENABLE_PEGASUSASTRO
#include <alpacacore/vendor/pegasusastro/pegasusastro_rotator_driver.h>

#include "fake_pegasusastro_falcon.h"
#endif
#ifdef ALPACACORE_ENABLE_ALNITAK
#include <alpacacore/vendor/alnitak/alnitak_covercalibrator_driver.h>

#include "fake_alnitak_flatpanel.h"
#endif
#ifdef ALPACACORE_ENABLE_DEEPSKYDAD
#include <alpacacore/vendor/deepskydad/deepskydad_covercalibrator_driver.h>

#include "fake_deepskydad_flatpanel.h"
#endif
#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
#include <alpacacore/vendor/primalucelab/primalucelab_alto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_ecco_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_focuser_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_giotto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_rotator_driver.h>

#include "fake_primalucelab.h"
#include "fake_primalucelab_alto.h"
#include "fake_primalucelab_ecco.h"
#include "fake_primalucelab_giotto.h"
#endif
#ifdef ALPACACORE_ENABLE_ASTROASIS
#include <alpacacore/vendor/astroasis/astroasis_focuser_driver.h>

#include "fake_astroasis_hid.h"
#include "locked_astroasis_hid_transport.h"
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

#include "alpaca_upstream_script.h"
#include "fake_http_client.h"
#endif
#ifdef ALPACACORE_ENABLE_WEEWX
#include <alpacacore/vendor/weewx/weewx_observingconditions_driver.h>

#include "fake_http_client.h"
#endif
#ifdef ALPACACORE_ENABLE_OPENMETEO
#include <alpacacore/vendor/openmeteo/openmeteo_observingconditions_driver.h>

#include "fake_http_client.h"
#endif
#ifdef ALPACACORE_ENABLE_OPENWEATHER
#include <alpacacore/vendor/openweather/openweather_observingconditions_driver.h>

#include "fake_http_client.h"
#endif
#ifdef ALPACACORE_ENABLE_ALLSKY
#include <alpacacore/vendor/allsky/allsky_observingconditions_driver.h>

#include "allsky_tiny_jpeg.h"
#include "fake_http_client.h"
#endif
#ifdef ALPACACORE_ENABLE_QHY
#include <alpacacore/vendor/qhy/qhy_camera_driver.h>
#include <alpacacore/vendor/qhy/qhy_cfw3_filterwheel_driver.h>
#include <alpacacore/vendor/qhy/qhy_filterwheel_driver.h>
#include <alpacacore/vendor/qhy/qhy_focuser_driver.h>

#include "fake_qhy_cfw3.h"
#include "fake_qhy_qfocuser.h"
#include "fake_qhy_sdk.h"
#include "locked_qhy_sdk.h"
#endif
#ifdef ALPACACORE_ENABLE_ALTAIR
#include <alpacacore/vendor/altair/altair_camera_driver.h>
#endif
#ifdef ALPACACORE_ENABLE_TOUPTEK
#include <alpacacore/vendor/touptek/touptek_camera_driver.h>
#include <alpacacore/vendor/touptek/touptek_filterwheel_driver.h>
#include <alpacacore/vendor/touptek/touptek_focuser_driver.h>
#include <alpacacore/vendor/touptek/touptek_thermal_switch_driver.h>

#include "fake_touptek_sdk.h"
#include "locked_touptek_sdk.h"
#endif
#if defined(ALPACACORE_ENABLE_IOPTRON) && defined(ALPACACORE_IOPTRON_POWERBOX)
#include "fake_ioptron_gpio.h"
#endif
#ifdef ALPACACORE_ENABLE_JACKERY
#include <alpacacore/vendor/jackery/jackery_config.h>
#include <alpacacore/vendor/jackery/jackery_safetymonitor_driver.h>
#include <alpacacore/vendor/jackery/jackery_switch_driver.h>

#include "fake_jackery_ble.h"
#endif
#if defined(ALPACACORE_ENABLE_TOUPTEK) && defined(ALPACACORE_TOUPTEK_STELLAVITA)
#include <alpacacore/vendor/touptek/touptek_switch_driver.h>

#include "fake_touptek_powerbox_sdk.h"
#endif
#ifdef ALPACACORE_ENABLE_SVBONY
#include <alpacacore/vendor/svbony/svbony_camera_driver.h>

#include "fake_svbony_sdk.h"
#endif
#ifdef ALPACACORE_ENABLE_SVBONY_POWER
#include <alpacacore/vendor/svbony/svbony_sv241_switch_driver.h>

#include "fake_svbony_sv241.h"
#endif
#ifdef ALPACACORE_ENABLE_SVBONY_FOCUSER
#include <alpacacore/vendor/svbony/svbony_sv242_focuser_driver.h>

#include "fake_svbony_sv242.h"
#endif
#ifdef ALPACACORE_ENABLE_PLAYERONE
#include <alpacacore/vendor/playerone/playerone_camera_driver.h>
#include <alpacacore/vendor/playerone/playerone_filterwheel_driver.h>
#include <alpacacore/vendor/playerone/playerone_switch_driver.h>

#include "fake_playerone_pw_sdk.h"
#include "fake_playerone_sdk.h"
#endif
#ifdef ALPACACORE_ENABLE_GPHOTO
#include <alpacacore/vendor/gphoto/gphoto_camera_driver.h>

#include "fake_gphoto_sdk.h"
#include "fake_raw_decoder.h"
#include "locked_gphoto_sdk.h"
#endif
#ifdef ALPACACORE_ENABLE_WANDERERASTRO
#include <alpacacore/vendor/wandererastro/wandererastro_box_switch_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_covercalibrator_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_filterwheel_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_rotator_driver.h>

#include "fake_serial_streamer.h"
#include "fake_wandererastro_rotator.h"
#endif

namespace {

using alpacacore::AlpacaDriver;
using alpacacore::AlpacaException;
using alpacacore::DeviceType;
using alpacacore::test::contract::ContractEntry;
namespace err = alpacacore::AlpacaError;
using alpacacore::test::error_code_of;
using alpacacore::test::worker_code_of;

using Probe = std::pair<std::string, std::function<void()>>;

// Out-of-range arguments that must be rejected with InvalidValue before the
// connection check (driver-lifecycle.instructions.md ASCOM contract precedence).
std::vector<Probe> invalid_value_probes(AlpacaDriver& d, DeviceType type) {
    std::vector<Probe> p;
    switch (type) {
        case DeviceType::Telescope: {
            auto& t = dynamic_cast<alpacacore::TelescopeDriver&>(d);
            p.push_back({"get_can_move_axis(-1)", [&] { (void)t.get_can_move_axis(-1); }});
            p.push_back({"get_can_move_axis(3)", [&] { (void)t.get_can_move_axis(3); }});
            p.push_back({"set_slew_settle_time(-1)", [&] { t.set_slew_settle_time(-1); }});
            p.push_back({"set_slew_settle_time(301)", [&] { t.set_slew_settle_time(301); }});
            // #2257: arguments invalid for every vendor; no probe depends on a vendor's own maximum.
            p.push_back({"pulse_guide(9, 100)", [&] { t.pulse_guide(9, 100); }});
            p.push_back({"pulse_guide(0, -1)", [&] { t.pulse_guide(0, -1); }});
            // #2292: above every vendor's bound (the largest, the CGX's, is 600 s; with none, kDefaultMaxPulseGuideMs).
            p.push_back({"pulse_guide(0, INT_MAX)", [&] { t.pulse_guide(0, std::numeric_limits<int>::max()); }});
            p.push_back({"move_axis(5, 0.1)", [&] { t.move_axis(5, 0.1); }});
            p.push_back({"move_axis(0, NaN)", [&] { t.move_axis(0, std::numeric_limits<double>::quiet_NaN()); }});
            p.push_back({"slew_to_coordinates(25, 0)", [&] { t.slew_to_coordinates(25.0, 0.0); }});
            p.push_back({"slew_to_coordinates(0, 91)", [&] { t.slew_to_coordinates(0.0, 91.0); }});
            p.push_back({"slew_to_coordinates_async(25, 0)", [&] { t.slew_to_coordinates_async(25.0, 0.0); }});
            p.push_back({"slew_to_coordinates_async(0, 91)", [&] { t.slew_to_coordinates_async(0.0, 91.0); }});
            p.push_back({"set_guide_rate_right_ascension(-1)", [&] { t.set_guide_rate_right_ascension(-1.0); }});
            p.push_back({"set_guide_rate_declination(-1)", [&] { t.set_guide_rate_declination(-1.0); }});
            // #2287: the members #2257 deferred, each with an argument invalid for every vendor.
            p.push_back({"set_side_of_pier(5)", [&] { t.set_side_of_pier(5); }});
            p.push_back({"set_tracking_rate(99)", [&] { t.set_tracking_rate(99); }});
            p.push_back({"set_target_right_ascension(25)", [&] { t.set_target_right_ascension(25.0); }});
            p.push_back({"set_target_declination(91)", [&] { t.set_target_declination(91.0); }});
            p.push_back({"slew_to_alt_az(91, 0)", [&] { t.slew_to_alt_az(91.0, 0.0); }});
            p.push_back({"slew_to_alt_az(45, 400)", [&] { t.slew_to_alt_az(45.0, 400.0); }});
            p.push_back({"slew_to_alt_az_async(91, 0)", [&] { t.slew_to_alt_az_async(91.0, 0.0); }});
            p.push_back({"slew_to_alt_az_async(45, 400)", [&] { t.slew_to_alt_az_async(45.0, 400.0); }});
            p.push_back({"sync_to_coordinates(25, 0)", [&] { t.sync_to_coordinates(25.0, 0.0); }});
            p.push_back({"sync_to_coordinates(0, 91)", [&] { t.sync_to_coordinates(0.0, 91.0); }});
            p.push_back({"sync_to_alt_az(91, 0)", [&] { t.sync_to_alt_az(91.0, 0.0); }});
            p.push_back({"sync_to_alt_az(45, 400)", [&] { t.sync_to_alt_az(45.0, 400.0); }});
            p.push_back({"set_right_ascension_rate(NaN)",
                         [&] { t.set_right_ascension_rate(std::numeric_limits<double>::quiet_NaN()); }});
            p.push_back({"set_declination_rate(NaN)",
                         [&] { t.set_declination_rate(std::numeric_limits<double>::quiet_NaN()); }});
            p.push_back(
                {"get_destination_side_of_pier(25, 0)", [&] { (void)t.get_destination_side_of_pier(25.0, 0.0); }});
            p.push_back(
                {"get_destination_side_of_pier(0, 91)", [&] { (void)t.get_destination_side_of_pier(0.0, 91.0); }});
            break;
        }
        case DeviceType::Switch: {
            auto& s = dynamic_cast<alpacacore::SwitchDriver&>(d);
            p.push_back({"get_switch_name(-1)", [&] { (void)s.get_switch_name(-1); }});
            p.push_back({"cancel_async(-1)", [&] { s.cancel_async(-1); }});
            break;
        }
        case DeviceType::FilterWheel: {
            auto& f = dynamic_cast<alpacacore::FilterWheelDriver&>(d);
            p.push_back({"set_position(-1)", [&] { f.set_position(-1); }});
            break;
        }
        case DeviceType::CoverCalibrator: {
            auto& c = dynamic_cast<alpacacore::CoverCalibratorDriver&>(d);
            p.push_back({"calibrator_on(-1)", [&] { c.calibrator_on(-1); }});
            break;
        }
        case DeviceType::ObservingConditions: {
            // A sensor name IObservingConditions does not define is InvalidValue, never NotImplemented.
            auto& o = dynamic_cast<alpacacore::ObservingConditionsDriver&>(d);
            p.push_back({"get_time_since_last_update(NoSuchSensor)",
                         [&] { (void)o.get_time_since_last_update("NoSuchSensor"); }});
            p.push_back(
                {"get_sensor_description(NoSuchSensor)", [&] { (void)o.get_sensor_description("NoSuchSensor"); }});
            p.push_back({"set_average_period(-1)", [&] { o.set_average_period(-1.0); }});
            break;
        }
        case DeviceType::Rotator: {
            // NaN is a static invalid argument: InvalidValue must win over NotConnected.
            auto& r = dynamic_cast<alpacacore::RotatorDriver&>(d);
            // NaN is built inside each lambda: the probes run after this block's scope has ended.
            p.push_back(
                {"set_target_position(NaN)", [&] { r.set_target_position(std::numeric_limits<double>::quiet_NaN()); }});
            p.push_back({"move(NaN)", [&] { r.move(std::numeric_limits<double>::quiet_NaN()); }});
            p.push_back({"sync(NaN)", [&] { r.sync(std::numeric_limits<double>::quiet_NaN()); }});
            p.push_back({"move_absolute(NaN)", [&] { r.move_absolute(std::numeric_limits<double>::quiet_NaN()); }});
            p.push_back({"move_mechanical(NaN)", [&] { r.move_mechanical(std::numeric_limits<double>::quiet_NaN()); }});
            break;
        }
        case DeviceType::Dome: {
            // A NaN angle is invalid whatever the dome is: InvalidValue must win over NotConnected.
            auto& m = dynamic_cast<alpacacore::DomeDriver&>(d);
            p.push_back({"slew_to_azimuth(NaN)", [&] { m.slew_to_azimuth(std::numeric_limits<double>::quiet_NaN()); }});
            p.push_back(
                {"slew_to_altitude(NaN)", [&] { m.slew_to_altitude(std::numeric_limits<double>::quiet_NaN()); }});
            p.push_back({"sync_to_azimuth(NaN)", [&] { m.sync_to_azimuth(std::numeric_limits<double>::quiet_NaN()); }});
            break;
        }
        case DeviceType::Camera: {
            // #2259: arguments invalid whatever the camera is. A bound only the connected camera knows (ExposureMax,
            // the supported bins, the sensor size) is a device probe, run on a connected host (camera_device_probes).
            auto& c = dynamic_cast<alpacacore::CameraDriver&>(d);
            p.push_back(
                {"start_exposure(NaN)", [&] { c.start_exposure(std::numeric_limits<double>::quiet_NaN(), true); }});
            p.push_back({"start_exposure(-1)", [&] { c.start_exposure(-1.0, true); }});
            // Too large for the microsecond conversion (above 2^63 us), whatever ExposureMax is.
            p.push_back({"start_exposure(1e15)", [&] { c.start_exposure(1e15, true); }});
            p.push_back({"set_bin_x(0)", [&] { c.set_bin_x(0); }});
            p.push_back({"set_bin_x(-1)", [&] { c.set_bin_x(-1); }});
            p.push_back({"set_bin_y(0)", [&] { c.set_bin_y(0); }});
            p.push_back({"set_bin_y(-1)", [&] { c.set_bin_y(-1); }});
            p.push_back({"set_num_x(0)", [&] { c.set_num_x(0); }});
            p.push_back({"set_num_x(-1)", [&] { c.set_num_x(-1); }});
            p.push_back({"set_num_y(0)", [&] { c.set_num_y(0); }});
            p.push_back({"set_num_y(-1)", [&] { c.set_num_y(-1); }});
            p.push_back({"set_start_x(-1)", [&] { c.set_start_x(-1); }});
            p.push_back({"set_start_y(-1)", [&] { c.set_start_y(-1); }});
            // #2487: a setpoint that is not a number is invalid whatever the camera is; a cooled camera refuses it
            // before the connection check. The values are built inside each lambda (the probes outlive this scope).
            p.push_back({"set_set_ccd_temperature(NaN)",
                         [&] { c.set_set_ccd_temperature(std::numeric_limits<double>::quiet_NaN()); }});
            p.push_back({"set_set_ccd_temperature(+inf)",
                         [&] { c.set_set_ccd_temperature(std::numeric_limits<double>::infinity()); }});
            p.push_back({"set_set_ccd_temperature(-inf)",
                         [&] { c.set_set_ccd_temperature(-std::numeric_limits<double>::infinity()); }});
            break;
        }
        default:
            break;
    }
    return p;
}

// #2259: the camera arguments only a connected camera can judge (canonical order step 3, after the connection check):
// a bin above MaxBin, a duration above ExposureMax and a frame wider than the sensor. Each lambda reads the bound when
// it runs, so the list can be built on a disconnected driver to read its names.
std::vector<Probe> camera_device_probes(AlpacaDriver& d) {
    auto& c = dynamic_cast<alpacacore::CameraDriver&>(d);
    std::vector<Probe> p;
    p.push_back({"set_bin_x(MaxBinX + 1)", [&c] { c.set_bin_x(c.get_max_bin_x() + 1); }});
    p.push_back({"set_bin_y(MaxBinY + 1)", [&c] { c.set_bin_y(c.get_max_bin_y() + 1); }});
    p.push_back({"start_exposure(2 x ExposureMax)", [&c] { c.start_exposure(2.0 * c.get_exposure_max(), true); }});
    return p;
}

// #2259: a frame wider than the sensor is refused at StartExposure, not at the NumX setter (ConformU sets a NumX beyond
// the sensor and expects StartExposure to refuse it). Not run while exposing: the NumX write it needs is refused then.
Probe camera_frame_beyond_sensor_probe(AlpacaDriver& d) {
    auto& c = dynamic_cast<alpacacore::CameraDriver&>(d);
    return {"start_exposure with NumX = CameraXSize + 1", [&c] {
                const int num_x = c.get_num_x();
                c.set_num_x(c.get_camera_x_size() + 1);
                struct Restore {
                    alpacacore::CameraDriver& c;
                    int num_x;
                    ~Restore() {
                        try {
                            c.set_num_x(num_x);
                        } catch (const std::exception&) {
                        }
                    }
                } restore{c, num_x};
                c.start_exposure(std::clamp(1.0, c.get_exposure_min(), c.get_exposure_max()), true);
            }};
}

// #2259: a value the camera accepts when idle, written while an exposure runs: InvalidOperation (canonical order step 4
// for the setters, step 5 for StartExposure). Each good value is the one the getter answered before the exposure.
struct CameraGoodValues {
    int bin_x = 1;
    int bin_y = 1;
    int num_x = 1;
    int num_y = 1;
    int start_x = 0;
    int start_y = 0;
    double duration = 1.0;
};

CameraGoodValues camera_good_values(alpacacore::CameraDriver& c) {
    CameraGoodValues g;
    g.bin_x = c.get_bin_x();
    g.bin_y = c.get_bin_y();
    g.num_x = c.get_num_x();
    g.num_y = c.get_num_y();
    g.start_x = c.get_start_x();
    g.start_y = c.get_start_y();
    g.duration = std::clamp(1.0, c.get_exposure_min(), c.get_exposure_max());
    return g;
}

// StartExposure comes last: a camera exempt from it (it supersedes the running exposure) starts a new one.
std::vector<Probe> camera_exposing_refusal_probes(AlpacaDriver& d, const CameraGoodValues& g) {
    auto& c = dynamic_cast<alpacacore::CameraDriver&>(d);
    std::vector<Probe> p;
    p.push_back({"set_bin_x(BinX)", [&c, g] { c.set_bin_x(g.bin_x); }});
    p.push_back({"set_bin_y(BinY)", [&c, g] { c.set_bin_y(g.bin_y); }});
    p.push_back({"set_num_x(NumX)", [&c, g] { c.set_num_x(g.num_x); }});
    p.push_back({"set_num_y(NumY)", [&c, g] { c.set_num_y(g.num_y); }});
    p.push_back({"set_start_x(StartX)", [&c, g] { c.set_start_x(g.start_x); }});
    p.push_back({"set_start_y(StartY)", [&c, g] { c.set_start_y(g.start_y); }});
    p.push_back({"start_exposure(a valid duration)", [&c, g] { c.start_exposure(g.duration, true); }});
    return p;
}

// The tier-1 probe list is the type's probes, plus a switch's SetSwitchValue range probes when its entry states a
// static range (with_static_switch_range); a focuser adds none, since every focuser clamps a Move to 0..MaxStep
// (contract_sweep.h with_clamping_focuser).
std::vector<Probe> invalid_value_probes(AlpacaDriver& d, const ContractEntry& e) {
    auto p = invalid_value_probes(d, e.type);
    if (e.type == DeviceType::Switch && e.switch_static_max_value >= 0.0) {
        auto& s = dynamic_cast<alpacacore::SwitchDriver&>(d);
        const int id = e.switch_writable_id;
        const double over = e.switch_static_max_value + 1.0;
        p.push_back(
            {"set_switch_value(writable id, MaxSwitchValue + 1)", [&s, id, over] { s.set_switch_value(id, over); }});
        p.push_back({"set_switch_value(writable id, -1)", [&s, id] { s.set_switch_value(id, -1.0); }});
    }
    return p;
}

// #2257: the state an InvalidValue probe runs in. Exposing (#2259): a camera connected with an exposure running.
enum class ProbeState { Disconnected, Connected, Parked, Exposing };

// A probe a driver fails today, by id (ContractEntry::id while disconnected, Tier2Host::id otherwise).
// - Known: a drift a driver PR fixes. That PR deletes its lines. The probe must still not answer InvalidValue,
//   so a fix that lands without deleting its lines fails the sweep.
// - Permanent: a member the driver does not implement. It keeps today's answer (NotConnected while
//   disconnected, NotImplemented once connected) and is never deleted.
// - Upstream: a proxy passes the value on, and the device behind it owns the limit. The proxy itself must not answer
//   InvalidValue, and the row is never deleted.
// One block per driver, so parallel driver PRs each delete their own hunk.
struct ProbeExemption {
    const char* id;
    ProbeState state;
    const char* probe;
    bool permanent;
    const char* reason;
};

constexpr bool kKnown = false;
constexpr bool kPermanent = true;
constexpr bool kUpstream = false;  // judged as a known row
constexpr ProbeState kOff = ProbeState::Disconnected;
constexpr ProbeState kOn = ProbeState::Connected;
constexpr ProbeState kParked = ProbeState::Parked;
constexpr ProbeState kExposing = ProbeState::Exposing;

// clang-format off
const std::vector<ProbeExemption> kProbeExemptions = {
    // #2487: gphoto and the iGuider have no cooler, so SetCCDTemperature is not implemented and keeps its answer.
    {"gphoto_camera", kOff, "set_set_ccd_temperature(NaN)", kPermanent, "no cooler: SetCCDTemperature is not implemented"},
    {"gphoto_camera", kOff, "set_set_ccd_temperature(+inf)", kPermanent, "no cooler: SetCCDTemperature is not implemented"},
    {"gphoto_camera", kOff, "set_set_ccd_temperature(-inf)", kPermanent, "no cooler: SetCCDTemperature is not implemented"},
    {"gphoto_camera", kOn, "set_set_ccd_temperature(NaN)", kPermanent, "no cooler: SetCCDTemperature is not implemented"},
    {"gphoto_camera", kOn, "set_set_ccd_temperature(+inf)", kPermanent, "no cooler: SetCCDTemperature is not implemented"},
    {"gphoto_camera", kOn, "set_set_ccd_temperature(-inf)", kPermanent, "no cooler: SetCCDTemperature is not implemented"},
    {"gphoto_camera", kExposing, "set_set_ccd_temperature(NaN)", kPermanent, "no cooler: SetCCDTemperature is not implemented"},
    {"gphoto_camera", kExposing, "set_set_ccd_temperature(+inf)", kPermanent, "no cooler: SetCCDTemperature is not implemented"},
    {"gphoto_camera", kExposing, "set_set_ccd_temperature(-inf)", kPermanent, "no cooler: SetCCDTemperature is not implemented"},
    {"iguider_camera", kOff, "set_set_ccd_temperature(NaN)", kPermanent, "no cooler: SetCCDTemperature is not implemented"},
    {"iguider_camera", kOff, "set_set_ccd_temperature(+inf)", kPermanent, "no cooler: SetCCDTemperature is not implemented"},
    {"iguider_camera", kOff, "set_set_ccd_temperature(-inf)", kPermanent, "no cooler: SetCCDTemperature is not implemented"},
    {"iguider_camera", kOn, "set_set_ccd_temperature(NaN)", kPermanent, "no cooler: SetCCDTemperature is not implemented"},
    {"iguider_camera", kOn, "set_set_ccd_temperature(+inf)", kPermanent, "no cooler: SetCCDTemperature is not implemented"},
    {"iguider_camera", kOn, "set_set_ccd_temperature(-inf)", kPermanent, "no cooler: SetCCDTemperature is not implemented"},
    {"iguider_camera", kExposing, "set_set_ccd_temperature(NaN)", kPermanent, "no cooler: SetCCDTemperature is not implemented"},
    {"iguider_camera", kExposing, "set_set_ccd_temperature(+inf)", kPermanent, "no cooler: SetCCDTemperature is not implemented"},
    {"iguider_camera", kExposing, "set_set_ccd_temperature(-inf)", kPermanent, "no cooler: SetCCDTemperature is not implemented"},

    // PrimaLuceLab ALTO: a cover motor with no calibrator, so CalibratorOn is not implemented and keeps its answer.
    {"primalucelab_covercalibrator", kOff, "calibrator_on(-1)", kPermanent, "no calibrator: CalibratorOn is not implemented"},
    {"primalucelab_covercalibrator", kOn, "calibrator_on(-1)", kPermanent, "no calibrator: CalibratorOn is not implemented"},

    // remotealpaca: the upstream mount decides the longest SlewSettleTime (#3909).
    {"remotealpaca_telescope", kOff, "set_slew_settle_time(301)", kUpstream, "the upstream mount owns the limit"},
    {"remotealpaca_telescope", kOn, "set_slew_settle_time(301)", kUpstream, "the upstream mount owns the limit"},
    {"remotealpaca_telescope", kParked, "set_slew_settle_time(301)", kUpstream, "the upstream mount owns the limit"},

    // Celestron NexStar: the guide rate needs the autoguider port, known only once connected.
    {"celestron_telescope", kOff, "set_guide_rate_right_ascension(-1)", kPermanent,
     "the rate depends on the autoguider port, known only once connected (#2257 decision 2026-11-16)"},
    {"celestron_telescope", kOff, "set_guide_rate_declination(-1)", kPermanent,
     "the rate depends on the autoguider port, known only once connected (#2257 decision 2026-11-16)"},

    // OnStep: the guide rate is read-only.
    {"onstep_telescope", kOff, "set_guide_rate_right_ascension(-1)", kPermanent, "guide rate is read-only on OnStep"},
    {"onstep_telescope", kOff, "set_guide_rate_declination(-1)", kPermanent, "guide rate is read-only on OnStep"},
    {"onstep_telescope", kOn, "set_guide_rate_right_ascension(-1)", kPermanent, "guide rate is read-only on OnStep"},
    {"onstep_telescope", kParked, "set_guide_rate_right_ascension(-1)", kPermanent, "guide rate is read-only on OnStep"},
    {"onstep_telescope", kOn, "set_guide_rate_declination(-1)", kPermanent, "guide rate is read-only on OnStep"},
    {"onstep_telescope", kParked, "set_guide_rate_declination(-1)", kPermanent, "guide rate is read-only on OnStep"},

    // Celestron CGX: CanSlew is false (only the async slew).
    {"celestron_telescope_cgx", kOff, "slew_to_coordinates(25, 0)", kPermanent, "CanSlew is false on the CGX"},
    {"celestron_telescope_cgx_tcp", kOff, "slew_to_coordinates(25, 0)", kPermanent, "CanSlew is false on the CGX"},
    {"celestron_telescope_cgx", kOff, "slew_to_coordinates(0, 91)", kPermanent, "CanSlew is false on the CGX"},
    {"celestron_telescope_cgx_tcp", kOff, "slew_to_coordinates(0, 91)", kPermanent, "CanSlew is false on the CGX"},
    {"celestron_telescope_cgx", kOn, "slew_to_coordinates(25, 0)", kPermanent, "CanSlew is false on the CGX"},
    {"celestron_telescope_cgx", kParked, "slew_to_coordinates(25, 0)", kPermanent, "CanSlew is false on the CGX"},
    {"celestron_telescope_cgx_tcp", kOn, "slew_to_coordinates(25, 0)", kPermanent, "CanSlew is false on the CGX"},
    {"celestron_telescope_cgx_tcp", kParked, "slew_to_coordinates(25, 0)", kPermanent, "CanSlew is false on the CGX"},
    {"celestron_telescope_cgx", kOn, "slew_to_coordinates(0, 91)", kPermanent, "CanSlew is false on the CGX"},
    {"celestron_telescope_cgx", kParked, "slew_to_coordinates(0, 91)", kPermanent, "CanSlew is false on the CGX"},
    {"celestron_telescope_cgx_tcp", kOn, "slew_to_coordinates(0, 91)", kPermanent, "CanSlew is false on the CGX"},
    {"celestron_telescope_cgx_tcp", kParked, "slew_to_coordinates(0, 91)", kPermanent, "CanSlew is false on the CGX"},
    // #2287, Sky-Watcher.
    {"skywatcher_telescope", kOff, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"skywatcher_telescope", kOn, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"skywatcher_telescope", kParked, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"skywatcher_telescope", kOff, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"skywatcher_telescope", kOn, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"skywatcher_telescope", kParked, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"skywatcher_telescope", kOff, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"skywatcher_telescope", kOn, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"skywatcher_telescope", kParked, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"skywatcher_telescope", kOff, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"skywatcher_telescope", kOn, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"skywatcher_telescope", kParked, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"skywatcher_telescope", kOff, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"skywatcher_telescope", kOn, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"skywatcher_telescope", kParked, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"skywatcher_telescope", kOff, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"skywatcher_telescope", kOn, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"skywatcher_telescope", kParked, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"skywatcher_telescope", kOff, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    {"skywatcher_telescope", kOn, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    {"skywatcher_telescope", kParked, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    {"skywatcher_telescope_serial", kOn, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"skywatcher_telescope_serial", kParked, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"skywatcher_telescope_serial", kOn, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"skywatcher_telescope_serial", kParked, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"skywatcher_telescope_serial", kOn, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"skywatcher_telescope_serial", kParked, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"skywatcher_telescope_serial", kOn, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"skywatcher_telescope_serial", kParked, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"skywatcher_telescope_serial", kOn, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"skywatcher_telescope_serial", kParked, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"skywatcher_telescope_serial", kOn, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"skywatcher_telescope_serial", kParked, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"skywatcher_telescope_serial", kOn, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    {"skywatcher_telescope_serial", kParked, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    // #2287, Celestron NexStar.
    {"celestron_telescope", kOff, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"celestron_telescope", kOn, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"celestron_telescope", kOff, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"celestron_telescope", kOn, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"celestron_telescope", kOff, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"celestron_telescope", kOn, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"celestron_telescope", kOff, "set_tracking_rate(99)", kPermanent, "set_tracking_rate is not implemented"},
    {"celestron_telescope", kOn, "set_tracking_rate(99)", kPermanent, "set_tracking_rate is not implemented"},
    {"celestron_telescope", kOff, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"celestron_telescope", kOn, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"celestron_telescope", kOff, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"celestron_telescope", kOn, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"celestron_telescope", kOff, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"celestron_telescope", kOn, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"celestron_telescope", kOff, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"celestron_telescope", kOn, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"celestron_telescope", kOff, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"celestron_telescope", kOn, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"celestron_telescope", kOff, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    {"celestron_telescope", kOn, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    // #2287, SynScan.
    {"synscan_telescope", kOff, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"synscan_telescope", kOn, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"synscan_telescope", kOff, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"synscan_telescope", kOn, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"synscan_telescope", kOff, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"synscan_telescope", kOn, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"synscan_telescope", kOff, "set_tracking_rate(99)", kPermanent, "set_tracking_rate is not implemented"},
    {"synscan_telescope", kOn, "set_tracking_rate(99)", kPermanent, "set_tracking_rate is not implemented"},
    {"synscan_telescope", kOff, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"synscan_telescope", kOn, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"synscan_telescope", kOff, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"synscan_telescope", kOn, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"synscan_telescope", kOff, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"synscan_telescope", kOn, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"synscan_telescope", kOff, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"synscan_telescope", kOn, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"synscan_telescope", kOff, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"synscan_telescope", kOn, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"synscan_telescope", kOff, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    {"synscan_telescope", kOn, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    // #2287, iOptron.
    {"ioptron_telescope", kOff, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"ioptron_telescope", kOn, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"ioptron_telescope", kParked, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"ioptron_telescope", kOff, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"ioptron_telescope", kOn, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"ioptron_telescope", kParked, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"ioptron_telescope", kOff, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"ioptron_telescope", kOn, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"ioptron_telescope", kParked, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"ioptron_telescope", kOff, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"ioptron_telescope", kOn, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"ioptron_telescope", kParked, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"ioptron_telescope", kOff, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    {"ioptron_telescope", kOn, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    {"ioptron_telescope", kParked, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    // #2287, ZWO AM.
    {"zwo_telescope", kOff, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"zwo_telescope", kOn, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"zwo_telescope", kParked, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"zwo_telescope", kOff, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"zwo_telescope", kOn, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"zwo_telescope", kParked, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"zwo_telescope", kOff, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"zwo_telescope", kOn, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"zwo_telescope", kParked, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"zwo_telescope", kOff, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"zwo_telescope", kOn, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"zwo_telescope", kParked, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"zwo_telescope", kOff, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"zwo_telescope", kOn, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"zwo_telescope", kParked, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"zwo_telescope", kOff, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"zwo_telescope", kOn, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"zwo_telescope", kParked, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"zwo_telescope", kOff, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"zwo_telescope", kOn, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"zwo_telescope", kParked, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"zwo_telescope", kOff, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"zwo_telescope", kOn, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"zwo_telescope", kParked, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"zwo_telescope", kOff, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    {"zwo_telescope", kOn, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    {"zwo_telescope", kParked, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    // Rainbow Astro: no pier-side write (CanSetPierSide false) and no rate offsets (CanSetRightAscensionRate and
    // CanSetDeclinationRate false). SyncToAltAz checks its arguments first, so its probes answer InvalidValue and need
    // no row.
    {"rainbowastro_telescope", kOff, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"rainbowastro_telescope", kOn, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"rainbowastro_telescope", kParked, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"rainbowastro_telescope", kOff, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"rainbowastro_telescope", kOn, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"rainbowastro_telescope", kParked, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"rainbowastro_telescope", kOff, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"rainbowastro_telescope", kOn, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"rainbowastro_telescope", kParked, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    // #2287, Bisque.
    {"bisque_telescope", kOff, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"bisque_telescope", kOn, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"bisque_telescope", kParked, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"bisque_telescope", kOff, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"bisque_telescope", kOn, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"bisque_telescope", kParked, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"bisque_telescope", kOff, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"bisque_telescope", kOn, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"bisque_telescope", kParked, "set_side_of_pier(5)", kPermanent, "set_side_of_pier is not implemented"},
    {"bisque_telescope", kOff, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"bisque_telescope", kOn, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"bisque_telescope", kParked, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"bisque_telescope", kOff, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"bisque_telescope", kOn, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"bisque_telescope", kParked, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"bisque_telescope", kOff, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"bisque_telescope", kOn, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"bisque_telescope", kParked, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"bisque_telescope", kOff, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"bisque_telescope", kOn, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"bisque_telescope", kParked, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"bisque_telescope", kOff, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"bisque_telescope", kOn, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"bisque_telescope", kParked, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"bisque_telescope", kOff, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    {"bisque_telescope", kOn, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    {"bisque_telescope", kParked, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    // #2287, Celestron CGX.
    {"celestron_telescope_cgx", kOff, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"celestron_telescope_cgx_tcp", kOff, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"celestron_telescope_cgx", kOn, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"celestron_telescope_cgx", kParked, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"celestron_telescope_cgx_tcp", kOn, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"celestron_telescope_cgx_tcp", kParked, "set_declination_rate(NaN)", kPermanent, "set_declination_rate is not implemented"},
    {"celestron_telescope_cgx", kOff, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"celestron_telescope_cgx_tcp", kOff, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"celestron_telescope_cgx", kOn, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"celestron_telescope_cgx", kParked, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"celestron_telescope_cgx_tcp", kOn, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"celestron_telescope_cgx_tcp", kParked, "set_right_ascension_rate(NaN)", kPermanent, "set_right_ascension_rate is not implemented"},
    {"celestron_telescope_cgx", kOff, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"celestron_telescope_cgx_tcp", kOff, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"celestron_telescope_cgx", kOn, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"celestron_telescope_cgx", kParked, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"celestron_telescope_cgx_tcp", kOn, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"celestron_telescope_cgx_tcp", kParked, "slew_to_alt_az(45, 400)", kPermanent, "slew_to_alt_az is not implemented"},
    {"celestron_telescope_cgx", kOff, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"celestron_telescope_cgx_tcp", kOff, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"celestron_telescope_cgx", kOn, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"celestron_telescope_cgx", kParked, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"celestron_telescope_cgx_tcp", kOn, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"celestron_telescope_cgx_tcp", kParked, "slew_to_alt_az(91, 0)", kPermanent, "slew_to_alt_az is not implemented"},
    {"celestron_telescope_cgx", kOff, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"celestron_telescope_cgx_tcp", kOff, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"celestron_telescope_cgx", kOn, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"celestron_telescope_cgx", kParked, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"celestron_telescope_cgx_tcp", kOn, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"celestron_telescope_cgx_tcp", kParked, "slew_to_alt_az_async(45, 400)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"celestron_telescope_cgx", kOff, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"celestron_telescope_cgx_tcp", kOff, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"celestron_telescope_cgx", kOn, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"celestron_telescope_cgx", kParked, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"celestron_telescope_cgx_tcp", kOn, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"celestron_telescope_cgx_tcp", kParked, "slew_to_alt_az_async(91, 0)", kPermanent, "slew_to_alt_az_async is not implemented"},
    {"celestron_telescope_cgx", kOff, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"celestron_telescope_cgx_tcp", kOff, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"celestron_telescope_cgx", kOn, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"celestron_telescope_cgx", kParked, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"celestron_telescope_cgx_tcp", kOn, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"celestron_telescope_cgx_tcp", kParked, "sync_to_alt_az(45, 400)", kPermanent, "sync_to_alt_az is not implemented"},
    {"celestron_telescope_cgx", kOff, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    {"celestron_telescope_cgx_tcp", kOff, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    {"celestron_telescope_cgx", kOn, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    {"celestron_telescope_cgx", kParked, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    {"celestron_telescope_cgx_tcp", kOn, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
    {"celestron_telescope_cgx_tcp", kParked, "sync_to_alt_az(91, 0)", kPermanent, "sync_to_alt_az is not implemented"},
};
// clang-format on

const char* probe_state_name(ProbeState state) {
    switch (state) {
        case ProbeState::Disconnected:
            return "disconnected";
        case ProbeState::Connected:
            return "connected";
        case ProbeState::Parked:
            return "parked";
        case ProbeState::Exposing:
            return "exposing";
    }
    return "?";
}

// Judges the code a probe's call answered, against its exemption in kProbeExemptions, if any.
void check_invalid_value_code(const std::string& id, ProbeState state, const std::string& name, int code) {
    const auto ex = std::find_if(kProbeExemptions.begin(), kProbeExemptions.end(), [&](const ProbeExemption& x) {
        return id == x.id && state == x.state && name == x.probe;
    });
    if (ex == kProbeExemptions.end()) {
        INFO(id << " " << probe_state_name(state) << " " << name);
        CHECK(code == err::InvalidValue);
    } else if (ex->permanent) {
        INFO(id << " " << name << " is not implemented (" << ex->reason << "): keeps today's answer");
        CHECK(code == (state == ProbeState::Disconnected ? err::NotConnected : err::NotImplemented));
    } else {
        INFO(id << " " << name << " is a known failure (" << ex->reason << "): delete its line once fixed");
        CHECK(code != err::InvalidValue);
    }
}

// Runs one InvalidValue probe on the test thread and judges its code.
void check_invalid_value_probe(const std::string& id, ProbeState state, const Probe& probe) {
    check_invalid_value_code(id, state, probe.first, error_code_of(probe.second));
}

// #2259: a good value written while an exposure runs, which a camera does not refuse with InvalidOperation today, by
// Tier2Host::id. Empty since GPhoto's CaptureSession rewrite (#1982). A known row's probe must still not answer
// InvalidOperation, so a fix that lands without deleting its line fails the sweep. A skipped row is not run at all: its
// answer depends on timing, so no outcome can be pinned.
struct ExposingRefusalExemption {
    const char* id;
    const char* probe;
    const char* reason;
    bool skipped = false;
};

// clang-format off
const std::vector<ExposingRefusalExemption> kExposingRefusalExemptions = {
};
// clang-format on

// Runs one good-value probe on a camera with an exposure running and checks the code its exemption, if any, allows.
[[maybe_unused]] void check_exposing_refusal_probe(const std::string& id, const Probe& probe) {
    const auto& [name, fn] = probe;
    const auto ex = std::find_if(kExposingRefusalExemptions.begin(), kExposingRefusalExemptions.end(),
                                 [&](const ExposingRefusalExemption& x) { return id == x.id && name == x.probe; });
    if (ex != kExposingRefusalExemptions.end() && ex->skipped) {
        INFO(id << " " << name << " while exposing is not run (" << ex->reason << ")");
        return;
    }
    const int code = error_code_of(fn);
    if (ex == kExposingRefusalExemptions.end()) {
        INFO(id << " " << name << " while exposing");
        CHECK(code == err::InvalidOperation);
    } else {
        INFO(id << " " << name << " while exposing is a known failure (" << ex->reason
                << "): delete its line once fixed");
        CHECK(code != err::InvalidOperation);
    }
}

// Operational properties and methods that must throw NotConnected while
// disconnected, with no early return that skips the check.
std::vector<Probe> not_connected_probes(AlpacaDriver& d, DeviceType type, const ContractEntry& entry) {
    std::vector<Probe> p;
    switch (type) {
        case DeviceType::Telescope: {
            auto& t = dynamic_cast<alpacacore::TelescopeDriver&>(d);
            p.push_back({"get_right_ascension", [&] { (void)t.get_right_ascension(); }});
            p.push_back({"get_declination", [&] { (void)t.get_declination(); }});
            p.push_back({"get_altitude", [&] { (void)t.get_altitude(); }});
            p.push_back({"get_azimuth", [&] { (void)t.get_azimuth(); }});
            p.push_back({"get_tracking", [&] { (void)t.get_tracking(); }});
            p.push_back({"get_slewing", [&] { (void)t.get_slewing(); }});
            p.push_back({"get_at_park", [&] { (void)t.get_at_park(); }});
            p.push_back({"get_at_home", [&] { (void)t.get_at_home(); }});
            p.push_back({"get_right_ascension_rate", [&] { (void)t.get_right_ascension_rate(); }});
            p.push_back({"get_declination_rate", [&] { (void)t.get_declination_rate(); }});
            p.push_back({"get_tracking_rate", [&] { (void)t.get_tracking_rate(); }});
            p.push_back({"get_target_right_ascension", [&] { (void)t.get_target_right_ascension(); }});
            p.push_back({"sync_to_target", [&] { t.sync_to_target(); }});
            p.push_back({"slew_to_target_async", [&] { t.slew_to_target_async(); }});
            p.push_back({"slew_to_target", [&] { t.slew_to_target(); }});
            p.push_back({"get_target_declination", [&] { (void)t.get_target_declination(); }});
            p.push_back({"slew_to_coordinates", [&] { t.slew_to_coordinates(1.0, 1.0); }});
            p.push_back({"abort_slew", [&] { t.abort_slew(); }});
            p.push_back({"get_is_pulse_guiding", [&] { (void)t.get_is_pulse_guiding(); }});
            // The client's own values are ASCOM members too: NotConnected while disconnected (the optics setters are
            // config injection, not ASCOM members, and are not probed; SlewSettleTime's setter is a member).
            p.push_back({"get_aperture_diameter", [&] { (void)t.get_aperture_diameter(); }});
            p.push_back({"get_aperture_area", [&] { (void)t.get_aperture_area(); }});
            p.push_back({"get_focal_length", [&] { (void)t.get_focal_length(); }});
            p.push_back({"get_slew_settle_time", [&] { (void)t.get_slew_settle_time(); }});
            p.push_back({"set_slew_settle_time(1)", [&] { t.set_slew_settle_time(1); }});
            // #3921: the reads only. The site setters are config injection too (the catalogs set SiteElevation before
            // a connect).
            p.push_back({"get_site_latitude", [&] { (void)t.get_site_latitude(); }});
            p.push_back({"get_site_longitude", [&] { (void)t.get_site_longitude(); }});
            p.push_back({"get_site_elevation", [&] { (void)t.get_site_elevation(); }});
            p.push_back({"get_sidereal_time", [&] { (void)t.get_sidereal_time(); }});
            break;
        }
        case DeviceType::Switch: {
            auto& s = dynamic_cast<alpacacore::SwitchDriver&>(d);
            p.push_back({"get_switch(0)", [&] { (void)s.get_switch(0); }});
            p.push_back({"get_switch_value(0)", [&] { (void)s.get_switch_value(0); }});
            // Write probe on the id the registry entry names (never scanned from CanWrite, which throws
            // NotConnected on most switches while disconnected and used to drop the probe silently).
            // The id is named per entry: a writable one, so the probe reaches the connection check on every driver.
            const int writable = entry.switch_writable_id;
            p.push_back({"set_switch(writable id)", [&s, writable] { s.set_switch(writable, false); }});
            break;
        }
        case DeviceType::FilterWheel: {
            auto& f = dynamic_cast<alpacacore::FilterWheelDriver&>(d);
            p.push_back({"get_position", [&] { (void)f.get_position(); }});
            p.push_back({"set_position(0)", [&] { f.set_position(0); }});
            break;
        }
        case DeviceType::Focuser: {
            auto& f = dynamic_cast<alpacacore::FocuserDriver&>(d);
            p.push_back({"get_position", [&] { (void)f.get_position(); }});
            p.push_back({"get_is_moving", [&] { (void)f.get_is_moving(); }});
            p.push_back({"get_max_step", [&] { (void)f.get_max_step(); }});
            p.push_back({"get_max_increment", [&] { (void)f.get_max_increment(); }});
            p.push_back({"move(0)", [&] { f.move(0); }});
            p.push_back({"halt", [&] { f.halt(); }});
            break;
        }
        case DeviceType::Rotator: {
            auto& r = dynamic_cast<alpacacore::RotatorDriver&>(d);
            p.push_back({"get_position", [&] { (void)r.get_position(); }});
            p.push_back({"get_is_moving", [&] { (void)r.get_is_moving(); }});
            p.push_back({"move(0)", [&] { r.move(0.0); }});
            p.push_back({"halt", [&] { r.halt(); }});
            break;
        }
        case DeviceType::Dome: {
            auto& m = dynamic_cast<alpacacore::DomeDriver&>(d);
            p.push_back({"get_slewing", [&] { (void)m.get_slewing(); }});
            p.push_back({"get_shutter_status", [&] { (void)m.get_shutter_status(); }});
            p.push_back({"get_at_park", [&] { (void)m.get_at_park(); }});
            p.push_back({"get_slaved", [&] { (void)m.get_slaved(); }});
            p.push_back({"abort_slew", [&] { m.abort_slew(); }});
            break;
        }
        case DeviceType::CoverCalibrator: {
            auto& c = dynamic_cast<alpacacore::CoverCalibratorDriver&>(d);
            p.push_back({"get_cover_state", [&] { (void)c.get_cover_state(); }});
            p.push_back({"get_calibrator_state", [&] { (void)c.get_calibrator_state(); }});
            p.push_back({"get_brightness", [&] { (void)c.get_brightness(); }});
            p.push_back({"get_max_brightness", [&] { (void)c.get_max_brightness(); }});
            // No open_cover probe: the Gemini Cover Lite has no cover and answers NotImplemented.
            break;
        }
        case DeviceType::ObservingConditions: {
            auto& o = dynamic_cast<alpacacore::ObservingConditionsDriver&>(d);
            p.push_back({"get_temperature", [&] { (void)o.get_temperature(); }});
            p.push_back({"get_humidity", [&] { (void)o.get_humidity(); }});
            p.push_back({"get_pressure", [&] { (void)o.get_pressure(); }});
            break;
        }
        case DeviceType::SafetyMonitor: {
            // Never connected: NotConnected, not false (only a lost link reads IsSafe false, decision 0009 rule 3).
            auto& m = dynamic_cast<alpacacore::SafetyMonitorDriver&>(d);
            p.push_back({"get_is_safe", [&] { (void)m.get_is_safe(); }});
            break;
        }
        case DeviceType::Camera: {
            auto& c = dynamic_cast<alpacacore::CameraDriver&>(d);
            p.push_back({"get_gain", [&] { (void)c.get_gain(); }});
            p.push_back({"get_image_ready", [&] { (void)c.get_image_ready(); }});
            p.push_back({"get_last_exposure_duration", [&] { (void)c.get_last_exposure_duration(); }});
            p.push_back({"get_last_exposure_start_time", [&] { (void)c.get_last_exposure_start_time(); }});
            p.push_back({"get_camera_state", [&] { (void)c.get_camera_state(); }});
            p.push_back({"get_percent_completed", [&] { (void)c.get_percent_completed(); }});
            p.push_back({"get_ccd_temperature", [&] { (void)c.get_ccd_temperature(); }});
            p.push_back({"get_cooler_on", [&] { (void)c.get_cooler_on(); }});
            p.push_back({"get_cooler_power", [&] { (void)c.get_cooler_power(); }});
            p.push_back({"get_set_ccd_temperature", [&] { (void)c.get_set_ccd_temperature(); }});
            p.push_back({"set_set_ccd_temperature", [&] { c.set_set_ccd_temperature(0.0); }});
            p.push_back({"set_cooler_on_true", [&] { c.set_cooler_on(true); }});
            p.push_back({"set_cooler_on_false", [&] { c.set_cooler_on(false); }});
            p.push_back({"start_exposure", [&] { c.start_exposure(1.0, true); }});
            p.push_back({"get_is_pulse_guiding", [&] { (void)c.get_is_pulse_guiding(); }});
            break;
        }
        default:
            break;
    }
    return p;
}

// Members a driver may not implement (capability off, vendor protocol without the command). While disconnected
// each must answer NotConnected, never NotImplemented: the connection check comes first, then the capability
// check (AGENTS.md "ASCOM contract precedence"). A probe that returns, or throws InvalidValue, is a static read
// or an argument check and passes; any other code fails.
std::vector<Probe> not_implemented_probes(AlpacaDriver& d, const ContractEntry& entry) {
    std::vector<Probe> p;
    switch (entry.type) {
        case DeviceType::Telescope: {
            auto& t = dynamic_cast<alpacacore::TelescopeDriver&>(d);
            p.push_back({"set_declination_rate", [&] { t.set_declination_rate(0.0); }});
            p.push_back({"set_right_ascension_rate", [&] { t.set_right_ascension_rate(0.0); }});
            p.push_back({"set_side_of_pier", [&] { t.set_side_of_pier(0); }});
            p.push_back({"get_does_refraction", [&] { (void)t.get_does_refraction(); }});
            p.push_back({"set_does_refraction", [&] { t.set_does_refraction(false); }});
            p.push_back({"get_guide_rate", [&] { (void)t.get_guide_rate(); }});
            p.push_back({"set_guide_rate", [&] { t.set_guide_rate(alpacacore::GuideRate{}); }});
            p.push_back({"set_tracking_rate", [&] { t.set_tracking_rate(0); }});
            // A non-sidereal rate reaches the capability branch that sidereal skips (OnStep, #1919).
            p.push_back({"set_tracking_rate(1)", [&] { t.set_tracking_rate(1); }});
            p.push_back({"set_tracking_rate(3)", [&] { t.set_tracking_rate(3); }});
            p.push_back({"find_home", [&] { t.find_home(); }});
            p.push_back({"park", [&] { t.park(); }});
            p.push_back({"unpark", [&] { t.unpark(); }});
            p.push_back({"set_tracking", [&] { t.set_tracking(false); }});
            p.push_back({"sync_to_coordinates", [&] { t.sync_to_coordinates(1.0, 1.0); }});
            p.push_back({"slew_to_coordinates_async", [&] { t.slew_to_coordinates_async(1.0, 1.0); }});
            p.push_back({"pulse_guide", [&] { t.pulse_guide(0, 0); }});
            p.push_back({"set_park", [&] { t.set_park(); }});
            p.push_back({"slew_to_alt_az", [&] { t.slew_to_alt_az(1.0, 1.0); }});
            p.push_back({"slew_to_alt_az_async", [&] { t.slew_to_alt_az_async(1.0, 1.0); }});
            p.push_back({"sync_to_alt_az", [&] { t.sync_to_alt_az(1.0, 1.0); }});
            for (int axis = 0; axis <= 2; ++axis) {
                p.push_back({"move_axis(" + std::to_string(axis) + ")", [&t, axis] { t.move_axis(axis, 0.0); }});
            }
            break;
        }
        case DeviceType::Camera: {
            auto& c = dynamic_cast<alpacacore::CameraDriver&>(d);
            p.push_back({"get_bayer_offset_x", [&] { (void)c.get_bayer_offset_x(); }});
            p.push_back({"get_bayer_offset_y", [&] { (void)c.get_bayer_offset_y(); }});
            p.push_back({"get_exposure_max", [&] { (void)c.get_exposure_max(); }});
            p.push_back({"get_exposure_min", [&] { (void)c.get_exposure_min(); }});
            p.push_back({"get_gain_max", [&] { (void)c.get_gain_max(); }});
            p.push_back({"get_gain_min", [&] { (void)c.get_gain_min(); }});
            p.push_back({"get_offset_max", [&] { (void)c.get_offset_max(); }});
            p.push_back({"get_offset_min", [&] { (void)c.get_offset_min(); }});
            p.push_back({"get_fast_readout", [&] { (void)c.get_fast_readout(); }});
            p.push_back({"set_fast_readout", [&] { c.set_fast_readout(false); }});
            p.push_back({"get_gains", [&] { (void)c.get_gains(); }});
            p.push_back({"get_offsets", [&] { (void)c.get_offsets(); }});
            p.push_back({"get_heat_sink_temperature", [&] { (void)c.get_heat_sink_temperature(); }});
            p.push_back({"get_sub_exposure_duration", [&] { (void)c.get_sub_exposure_duration(); }});
            p.push_back({"set_sub_exposure_duration", [&] { c.set_sub_exposure_duration(0.0); }});
            p.push_back({"pulse_guide", [&] { c.pulse_guide(0, 0); }});
            p.push_back({"stop_exposure", [&] { c.stop_exposure(); }});
            p.push_back({"get_electrons_per_adu", [&] { (void)c.get_electrons_per_adu(); }});
            p.push_back({"get_full_well_capacity", [&] { (void)c.get_full_well_capacity(); }});
            p.push_back({"get_readout_mode", [&] { (void)c.get_readout_mode(); }});
            p.push_back({"set_readout_mode", [&] { c.set_readout_mode(0); }});
            // Index 1: out of range on a Normal-only camera (InvalidValue), a real mode elsewhere (NotConnected).
            p.push_back({"set_readout_mode(1)", [&] { c.set_readout_mode(1); }});
            p.push_back({"get_readout_modes", [&] { (void)c.get_readout_modes(); }});
            p.push_back({"get_offset", [&] { (void)c.get_offset(); }});
            p.push_back({"set_offset", [&] { c.set_offset(0); }});
            p.push_back({"set_gain", [&] { c.set_gain(0); }});
            break;
        }
        case DeviceType::Switch: {
            // Id 0 and the entry's writable id: a read-only port or a switch without async control must not
            // answer NotImplemented before the connection check (iOptron, ToupTek StellaVita).
            auto& s = dynamic_cast<alpacacore::SwitchDriver&>(d);
            for (const int id : {0, entry.switch_writable_id}) {
                const std::string at = "(" + std::to_string(id) + ")";
                p.push_back({"set_switch" + at, [&s, id] { s.set_switch(id, false); }});
                p.push_back({"set_async" + at, [&s, id] { s.set_async(id, false); }});
                p.push_back({"set_switch_value" + at, [&s, id] { s.set_switch_value(id, 0.0); }});
                p.push_back({"set_async_value" + at, [&s, id] { s.set_async_value(id, 0.0); }});
                p.push_back({"cancel_async" + at, [&s, id] { s.cancel_async(id); }});
            }
            break;
        }
        case DeviceType::Focuser: {
            auto& f = dynamic_cast<alpacacore::FocuserDriver&>(d);
            p.push_back({"get_step_size", [&] { (void)f.get_step_size(); }});
            p.push_back({"get_temp_comp", [&] { (void)f.get_temp_comp(); }});
            p.push_back({"set_temp_comp", [&] { f.set_temp_comp(false); }});
            p.push_back({"get_temperature", [&] { (void)f.get_temperature(); }});
            break;
        }
        case DeviceType::FilterWheel: {
            auto& f = dynamic_cast<alpacacore::FilterWheelDriver&>(d);
            p.push_back({"get_focus_offsets", [&] { (void)f.get_focus_offsets(); }});
            p.push_back({"set_focus_offsets", [&] { f.set_focus_offsets({}); }});
            p.push_back({"get_names", [&] { (void)f.get_names(); }});
            p.push_back({"set_names", [&] { f.set_names({}); }});
            break;
        }
        case DeviceType::Rotator: {
            auto& r = dynamic_cast<alpacacore::RotatorDriver&>(d);
            p.push_back({"get_mechanical_position", [&] { (void)r.get_mechanical_position(); }});
            p.push_back({"get_target_position", [&] { (void)r.get_target_position(); }});
            p.push_back({"set_target_position", [&] { r.set_target_position(0.0); }});
            p.push_back({"get_reverse", [&] { (void)r.get_reverse(); }});
            p.push_back({"set_reverse", [&] { r.set_reverse(false); }});
            p.push_back({"move_absolute", [&] { r.move_absolute(0.0); }});
            p.push_back({"move_mechanical", [&] { r.move_mechanical(0.0); }});
            p.push_back({"sync", [&] { r.sync(0.0); }});
            break;
        }
        case DeviceType::Dome: {
            // A roll-off roof has no azimuth or altitude, a dome may have no shutter control, home, park or slaving.
            auto& m = dynamic_cast<alpacacore::DomeDriver&>(d);
            p.push_back({"get_azimuth", [&] { (void)m.get_azimuth(); }});
            p.push_back({"get_altitude", [&] { (void)m.get_altitude(); }});
            p.push_back({"get_at_home", [&] { (void)m.get_at_home(); }});
            p.push_back({"slew_to_azimuth", [&] { m.slew_to_azimuth(0.0); }});
            p.push_back({"slew_to_altitude", [&] { m.slew_to_altitude(0.0); }});
            p.push_back({"sync_to_azimuth", [&] { m.sync_to_azimuth(0.0); }});
            p.push_back({"find_home", [&] { m.find_home(); }});
            p.push_back({"park", [&] { m.park(); }});
            p.push_back({"set_park", [&] { m.set_park(); }});
            p.push_back({"open_shutter", [&] { m.open_shutter(); }});
            p.push_back({"close_shutter", [&] { m.close_shutter(); }});
            p.push_back({"set_slaved", [&] { m.set_slaved(true); }});
            break;
        }
        case DeviceType::CoverCalibrator: {
            auto& c = dynamic_cast<alpacacore::CoverCalibratorDriver&>(d);
            p.push_back({"open_cover", [&] { c.open_cover(); }});
            p.push_back({"close_cover", [&] { c.close_cover(); }});
            p.push_back({"halt_cover", [&] { c.halt_cover(); }});
            break;
        }
        case DeviceType::ObservingConditions: {
            auto& o = dynamic_cast<alpacacore::ObservingConditionsDriver&>(d);
            p.push_back({"get_cloud_cover", [&] { (void)o.get_cloud_cover(); }});
            p.push_back({"get_rain_rate", [&] { (void)o.get_rain_rate(); }});
            p.push_back({"get_sky_brightness", [&] { (void)o.get_sky_brightness(); }});
            p.push_back({"get_sky_quality", [&] { (void)o.get_sky_quality(); }});
            p.push_back({"get_sky_temperature", [&] { (void)o.get_sky_temperature(); }});
            p.push_back({"get_star_fwhm", [&] { (void)o.get_star_fwhm(); }});
            p.push_back({"get_wind_direction", [&] { (void)o.get_wind_direction(); }});
            p.push_back({"get_wind_gust", [&] { (void)o.get_wind_gust(); }});
            p.push_back({"get_wind_speed", [&] { (void)o.get_wind_speed(); }});
            break;
        }
        default:
            break;
    }
    return p;
}

// Static capability getters: readable while disconnected (they must not throw).
std::vector<Probe> can_getter_probes(AlpacaDriver& d, const ContractEntry& entry) {
    std::vector<Probe> p;
    switch (entry.type) {
        case DeviceType::Telescope: {
            auto& t = dynamic_cast<alpacacore::TelescopeDriver&>(d);
            p.push_back({"get_can_slew", [&] { (void)t.get_can_slew(); }});
            p.push_back({"get_can_slew_async", [&] { (void)t.get_can_slew_async(); }});
            p.push_back({"get_can_slew_alt_az", [&] { (void)t.get_can_slew_alt_az(); }});
            p.push_back({"get_can_sync", [&] { (void)t.get_can_sync(); }});
            p.push_back({"get_can_park", [&] { (void)t.get_can_park(); }});
            p.push_back({"get_can_unpark", [&] { (void)t.get_can_unpark(); }});
            p.push_back({"get_can_find_home", [&] { (void)t.get_can_find_home(); }});
            p.push_back({"get_can_pulse_guide", [&] { (void)t.get_can_pulse_guide(); }});
            p.push_back({"get_can_set_tracking", [&] { (void)t.get_can_set_tracking(); }});
            p.push_back({"get_can_set_declination_rate", [&] { (void)t.get_can_set_declination_rate(); }});
            p.push_back({"get_can_set_guide_rates", [&] { (void)t.get_can_set_guide_rates(); }});
            p.push_back({"get_can_set_park", [&] { (void)t.get_can_set_park(); }});
            p.push_back({"get_can_set_pier_side", [&] { (void)t.get_can_set_pier_side(); }});
            p.push_back({"get_can_set_right_ascension_rate", [&] { (void)t.get_can_set_right_ascension_rate(); }});
            p.push_back({"get_can_slew_alt_az_async", [&] { (void)t.get_can_slew_alt_az_async(); }});
            p.push_back({"get_can_sync_alt_az", [&] { (void)t.get_can_sync_alt_az(); }});
            break;
        }
        case DeviceType::Camera: {
            auto& c = dynamic_cast<alpacacore::CameraDriver&>(d);
            p.push_back({"get_can_abort_exposure", [&] { (void)c.get_can_abort_exposure(); }});
            p.push_back({"get_can_stop_exposure", [&] { (void)c.get_can_stop_exposure(); }});
            p.push_back({"get_can_pulse_guide", [&] { (void)c.get_can_pulse_guide(); }});
            p.push_back({"get_can_asymmetric_bin", [&] { (void)c.get_can_asymmetric_bin(); }});
            p.push_back({"get_can_fast_readout", [&] { (void)c.get_can_fast_readout(); }});
            p.push_back({"get_can_get_cooler_power", [&] { (void)c.get_can_get_cooler_power(); }});
            p.push_back({"get_can_set_ccd_temperature", [&] { (void)c.get_can_set_ccd_temperature(); }});
            break;
        }
        case DeviceType::Rotator: {
            auto& r = dynamic_cast<alpacacore::RotatorDriver&>(d);
            p.push_back({"get_can_reverse", [&] { (void)r.get_can_reverse(); }});
            break;
        }
        case DeviceType::Dome: {
            auto& m = dynamic_cast<alpacacore::DomeDriver&>(d);
            p.push_back({"get_can_find_home", [&] { (void)m.get_can_find_home(); }});
            p.push_back({"get_can_park", [&] { (void)m.get_can_park(); }});
            p.push_back({"get_can_set_altitude", [&] { (void)m.get_can_set_altitude(); }});
            p.push_back({"get_can_set_azimuth", [&] { (void)m.get_can_set_azimuth(); }});
            p.push_back({"get_can_set_park", [&] { (void)m.get_can_set_park(); }});
            p.push_back({"get_can_set_shutter", [&] { (void)m.get_can_set_shutter(); }});
            p.push_back({"get_can_slave", [&] { (void)m.get_can_slave(); }});
            p.push_back({"get_can_sync_azimuth", [&] { (void)m.get_can_sync_azimuth(); }});
            break;
        }
        case DeviceType::Focuser: {
            auto& f = dynamic_cast<alpacacore::FocuserDriver&>(d);
            p.push_back({"get_absolute", [&] { (void)f.get_absolute(); }});
            break;
        }
        case DeviceType::Switch: {
            // Per-id reads: answered statically or NotConnected as the entry states (case_can_getters).
            auto& s = dynamic_cast<alpacacore::SwitchDriver&>(d);
            const int id = entry.switch_writable_id;
            p.push_back({"get_can_write(writable id)", [&s, id] { (void)s.get_can_write(id); }});
            p.push_back({"get_can_async(writable id)", [&s, id] { (void)s.get_can_async(id); }});
            break;
        }
        default:
            break;
    }
    return p;
}

// Which entries have a tier-1 subject. InvalidValue: the entry states no reason for lacking a probe. Can getters:
// the types whose Can* reads can_getter_probes lists (the interface of the others has none).
bool has_invalid_subject(const ContractEntry& e) { return std::string(e.no_invalid_probe_reason).empty(); }
bool has_can_subject(const ContractEntry& e) {
    switch (e.type) {
        case DeviceType::Telescope:
        case DeviceType::Camera:
        case DeviceType::Rotator:
        case DeviceType::Focuser:
        case DeviceType::Switch:
        case DeviceType::Dome:
            return true;
        default:
            return false;
    }
}

// ---- case bodies ----------------------------------------------------------
// [[maybe_unused]]: a vendors-off build expands CONTRACT_SWEEP_ENTRIES to nothing, so no case
// references them and -Werror=unused-function would otherwise fail that build.

[[maybe_unused]] void case_invalid_before_not_connected(const ContractEntry& e) {
    auto d = e.make(0);
    REQUIRE(d != nullptr);
    REQUIRE_FALSE(d->get_connected());
    // A stale static max would turn the range probes into in-range writes, which answer NotConnected.
    if (e.type == DeviceType::Switch && e.switch_static_max_value >= 0.0) {
        INFO(e.id);
        CHECK(dynamic_cast<alpacacore::SwitchDriver&>(*d).get_max_switch_value(e.switch_writable_id) ==
              e.switch_static_max_value);
    }
    // Registered only for an entry with probes (has_invalid_subject); the guard case pins that.
    const auto probes = invalid_value_probes(*d, e);
    REQUIRE_FALSE(probes.empty());
    for (const auto& p : probes) check_invalid_value_probe(e.id, ProbeState::Disconnected, p);
}

[[maybe_unused]] void case_operations_throw_not_connected(const ContractEntry& e) {
    auto d = e.make(0);
    REQUIRE(d != nullptr);
    const auto probes = not_connected_probes(*d, e.type, e);
    REQUIRE_FALSE(probes.empty());
    for (const auto& [name, fn] : probes) {
        INFO(e.id << " " << name);
        CHECK(error_code_of(fn) == err::NotConnected);
    }
    // Not-implemented members: NotConnected first, never NotImplemented.
    for (const auto& [name, fn] : not_implemented_probes(*d, e)) {
        INFO(e.id << " " << name << " must answer NotConnected while disconnected");
        const int code = error_code_of(fn);
        CHECK((code == 0 || code == err::NotConnected || code == err::InvalidValue));
    }
    if (e.type == DeviceType::Switch) {
        auto& s = dynamic_cast<alpacacore::SwitchDriver&>(*d);
        const int id = e.switch_writable_id;
        INFO(e.id << " switch_caps_source: " << e.switch_caps_source);
        REQUIRE(id >= 0);
        REQUIRE(std::string(e.switch_caps_source).size() > 0);
        using alpacacore::test::contract::DisconnectedRead;
        // Static: the read returns. NotConnected: it throws that code. Any other code is a defect.
        const auto expect = [&](const char* name, DisconnectedRead mode, const std::function<void()>& fn) {
            INFO(e.id << " " << name);
            CHECK(error_code_of(fn) == (mode == DisconnectedRead::Static ? 0 : err::NotConnected));
        };
        expect("get_max_switch", e.switch_max_disconnected, [&] { (void)s.get_max_switch(); });
        expect("get_can_write(id)", e.switch_caps_disconnected, [&] { (void)s.get_can_write(id); });
        expect("get_can_async(id)", e.switch_caps_disconnected, [&] { (void)s.get_can_async(id); });
        if (e.switch_max_disconnected == DisconnectedRead::Static) {
            INFO(e.id << " writable id " << id << " must be inside the static MaxSwitch");
            CHECK(s.get_max_switch() > id);
        }
    }
}

[[maybe_unused]] void case_device_state_empty(const ContractEntry& e) {
    auto d = e.make(0);
    REQUIRE(d != nullptr);
    const auto state = d->get_device_state();
    CHECK(state.empty());
}

[[maybe_unused]] void case_interface_version(const ContractEntry& e) {
    auto d = e.make(0);
    REQUIRE(d != nullptr);
    CHECK(d->get_device_type() == e.type);
    CHECK(d->get_interface_version() == e.interface_version);
}

[[maybe_unused]] void case_driver_version(const ContractEntry& e) {
    auto d = e.make(0);
    REQUIRE(d != nullptr);
    CHECK(d->get_driver_version() == alpacacore::kVersion);
}

[[maybe_unused]] void case_unique_id(const ContractEntry& e) {
    auto a = e.make(0);
    auto b = e.make(3);
    REQUIRE(a != nullptr);
    REQUIRE(b != nullptr);
    CHECK_FALSE(a->get_unique_id().empty());
    CHECK_FALSE(b->get_unique_id().empty());
    CHECK(a->get_unique_id() != b->get_unique_id());
}

[[maybe_unused]] void case_unsupported_action(const ContractEntry& e) {
    auto d = e.make(0);
    REQUIRE(d != nullptr);
    auto advertised = d->get_supported_actions();
    auto expected = e.actions;
    std::sort(advertised.begin(), advertised.end());
    std::sort(expected.begin(), expected.end());
    CHECK(advertised == expected);
    for (const auto& name : e.actions) {
        INFO("advertised action " << name);
        CHECK(d->can_action(name));
    }
    CHECK_FALSE(d->can_action("no-such-action"));
    const int a = error_code_of([&] { (void)d->action("no-such-action", ""); });
    CHECK(a == err::ActionNotImplemented);
    // Command*: forwarded to the device (NotConnected while disconnected) or unsupported.
    const int want = e.command_passthrough ? err::NotConnected : err::NotImplemented;
    CHECK(error_code_of([&] { d->command_blind("x"); }) == want);
    CHECK(error_code_of([&] { (void)d->command_bool("x"); }) == want);
    CHECK(error_code_of([&] { (void)d->command_string("x"); }) == want);
}

// Every error a disconnected driver raises is in the ASCOM-reserved range, and
// "not supported" is never the generic DriverException.
[[maybe_unused]] void case_error_vocabulary(const ContractEntry& e) {
    auto d = e.make(0);
    REQUIRE(d != nullptr);
    std::vector<Probe> all;
    for (auto&& p : invalid_value_probes(*d, e.type)) all.push_back(std::move(p));
    for (auto&& p : not_connected_probes(*d, e.type, e)) all.push_back(std::move(p));
    all.push_back({"action", [&] { (void)d->action("no-such-action", ""); }});
    all.push_back({"command_blind", [&] { d->command_blind("x"); }});
    all.push_back({"command_bool", [&] { (void)d->command_bool("x"); }});
    all.push_back({"command_string", [&] { (void)d->command_string("x"); }});
    for (const auto& [name, fn] : all) {
        INFO(e.id << " " << name);
        const int code = error_code_of(fn);
        if (code == 0) continue;  // returned normally: the NotConnected case owns that
        CHECK(code != err::DriverException);
        CHECK(code != err::UnspecifiedError);
        CHECK(code >= 0x400);
        CHECK(code < 0x500);
    }
}

// Filter wheels while disconnected (AGENTS.md "FilterWheel semantics"): every name is non-empty, and a names
// write and an offsets write are accepted and read back. One case over all filter wheel entries; it is
// registered once, not per entry, because the registry macro carries no device-type kind. Most drivers size
// their name and offset vectors only at connect, so a fresh disconnected read is empty: the non-empty-name loop
// then checks nothing, and the write legs use a fixed five-slot list so the read-back is not `{} == {}`.
[[maybe_unused]] void case_filterwheel_names_offsets_disconnected(const ContractEntry& e) {
    INFO(e.id);
    auto d = e.make(0);
    REQUIRE(d != nullptr);
    auto& f = dynamic_cast<alpacacore::FilterWheelDriver&>(*d);
    REQUIRE_FALSE(f.get_connected());
    std::vector<std::string> names;
    CHECK(error_code_of([&] { names = f.get_names(); }) == 0);
    for (const auto& n : names) {
        INFO(e.id << " name '" << n << "'");
        CHECK_FALSE(n.empty());
    }
    std::vector<std::string> written = names;
    written.resize(names.empty() ? 5 : names.size());
    for (std::size_t i = 0; i < written.size(); ++i) written[i] = "Sweep " + std::to_string(i + 1);
    CHECK(error_code_of([&] { f.set_names(written); }) == 0);
    CHECK(f.get_names() == written);
    std::vector<int> offsets;
    CHECK(error_code_of([&] { offsets = f.get_focus_offsets(); }) == 0);
    std::vector<int> written_offsets = offsets;
    written_offsets.resize(offsets.empty() ? 5 : offsets.size());
    for (std::size_t i = 0; i < written_offsets.size(); ++i) written_offsets[i] = static_cast<int>(10 * (i + 1));
    CHECK(error_code_of([&] { f.set_focus_offsets(written_offsets); }) == 0);
    CHECK(f.get_focus_offsets() == written_offsets);
}

[[maybe_unused]] void case_can_getters(const ContractEntry& e) {
    auto d = e.make(0);
    REQUIRE(d != nullptr);
    const auto probes = can_getter_probes(*d, e);
    REQUIRE_FALSE(probes.empty());
    // A switch states per entry whether CanWrite/CanAsync answer statically or throw NotConnected.
    const int expected = e.type == DeviceType::Switch && e.switch_caps_disconnected ==
                                                             alpacacore::test::contract::DisconnectedRead::NotConnected
                             ? err::NotConnected
                             : 0;
    for (const auto& [name, fn] : probes) {
        INFO(e.id << " " << name);
        CHECK(error_code_of(fn) == expected);
    }
    if (e.type == DeviceType::Telescope) {
        auto& t = dynamic_cast<alpacacore::TelescopeDriver&>(*d);
        CHECK(t.get_can_move_axis(0) == e.can_move_axis[0]);
        CHECK(t.get_can_move_axis(1) == e.can_move_axis[1]);
        CHECK(t.get_can_move_axis(2) == e.can_move_axis[2]);
    }
}

// ---------------------------------------------------------------------------
// Tier 2 (issue #655): the connected half of the sweep, one host per
// kFakeConnectableRoster row. contract_sweep.h keeps the roster a literal
// three-field array because docs-drift check 13 parses it; the connect recipe and
// the per-case expectations live here in CONTRACT_SWEEP_TIER2_HOSTS, and a non-vacuity case pins the
// two lists to each other in both directions.
// ---------------------------------------------------------------------------

// A driver together with the fake it talks to. The fake is declared first so it is
// destroyed after the driver.
struct Hosted {
    std::shared_ptr<void> fake;
    std::unique_ptr<AlpacaDriver> driver;
};

struct Tier2Host {
    const char* id;           // ctest stem: <vendor>_<devicetype>, plus _serial for the second Sky-Watcher fake
    const char* vendor;       // roster row
    const char* device_type;  // roster row
    const char* fake_header;  // roster row
    DeviceType type;
    const char* hosts_registry_id;  // the tier-1 registry entry whose backend the fake exercises
    // A driver over the fake that reaches Connected. `hold` asks the fake to keep the handshake
    // open long enough that Connecting is observably true; a host that cannot says so through
    // can_hold_connect.
    std::function<Hosted(bool hold)> connectable;
    bool can_hold_connect;
    // A driver whose connect must fail, or empty with failing_unavailable naming why and the source.
    std::function<Hosted()> failing;
    const char* failing_unavailable;
    // A row with can_hold_connect == false cannot show Connecting reading true (its fake completes the
    // handshake at once), so it states why and the source here; the case then asserts only that the first
    // sample after connect() is Connecting or Connected. Never left empty for such a row.
    const char* connecting_unobservable = nullptr;
    // Telescope rows whose fake cannot reach a parked state (CanPark false, or a park the fake cannot answer)
    // say why and where here, and case_t2_async_initiators then skips the Park leg. Null on every row that parks.
    const char* park_unavailable = nullptr;
    // A telescope row whose driver's Park still waits for the mount to arrive (not yet asynchronous) names the issue
    // here. case_t2_async_initiators then skips the Park leg rather than pass it on a fake whose park lands at once;
    // the parked cases still park the mount. Null once the driver's Park returns at once.
    const char* park_waits_for_mount = nullptr;
    // Likewise for MoveAxis(axis, 0) on a row whose fake does not answer the rate command. A row whose driver
    // reports CanMoveAxis false on every axis needs no reason: there is no call to time.
    const char* move_axis_unavailable = nullptr;
    // A telescope row whose fake accepts park() but never reports AtPark says why here, and the parked
    // InvalidValue case (#2257) then skips it.
    const char* at_park_unreachable = nullptr;
    // The connectable driver built on the caller's task clock, for a row whose driver is `adopted` in decision 0005.
    // The parked case builds it on a FakeTaskClock and steps that clock until AtPark, so a driver timer in the Park
    // body is never waited out in real time (0005 rule 2); empty means the case waits for AtPark in real time.
    std::function<Hosted(alpacacore::util::TaskClock&)> connectable_on_clock = nullptr;
    // Run on a connected row before the cases that read its measured state, for a driver that has no sensor value
    // at Connect: it steps the row's fake until the device has measured (the allsky camera needs a frame 5 minutes
    // older at night). Empty on every row whose Connect fetches its first values.
    std::function<void(Hosted&)> after_connect = nullptr;
    // A camera row whose fake delivers an image only when told to: starts a short exposure that ends with one. Empty on
    // every row whose healthy fake completes a StartExposure by itself.
    std::function<void(Hosted&, double seconds)> expose = nullptr;
};

using Clock = std::chrono::steady_clock;

// Handshake hold for fakes that have the knob, and the part of it Connected is checked inside.
constexpr std::chrono::milliseconds kHoldDelay{300};
constexpr std::chrono::milliseconds kHoldWindow{100};
// How long a held connect may take to reach its fake's hold (connect_hold_gate.h): far past any connect's set-up.
constexpr std::chrono::seconds kGateEntryBound{10};
// Per-row holds, each longer than kHoldWindow and shorter than that row's own reply timeout.
constexpr std::chrono::milliseconds kSerialBoardHold{150};  // Sky-Watcher serial: response_timeout_ms is 300
constexpr std::chrono::milliseconds kFlatPanelHold{300};    // Gemini flat panel: handshake read timeout is 2 s
constexpr std::chrono::milliseconds kQhyOpenHold{300};      // QHY: the SDK open_camera call, no reply timeout
constexpr std::chrono::milliseconds kHold{300};  // generic hold for rows whose reply timeout is >= 1.5 s or has none
constexpr std::chrono::milliseconds kUdpMountHold{150};   // Sky-Watcher UDP: response_timeout_ms is 250
constexpr std::chrono::milliseconds kCfw3Hold{200};       // QHY CFW3: reply_timeout_ms is 300 (VRS reply held)
constexpr std::chrono::milliseconds kDewHeaterHold{200};  // Celestron dew heater: the AUX exchange timeout is 500 ms
// Upper bound on how long the connect() call itself may take (it must hand back without waiting for the
// handshake). A constant of its own, never a hold length: it is not derived from, and must not equal, any hold.
constexpr std::chrono::milliseconds kConnectCallBound{1000};
constexpr int kHeldReplyTimeoutMs = 1000;  // mount-server rows raise their reply timeout to this in the hold case

struct ConnectObservation {
    bool saw_connecting = false;
    bool first_sample_in_flight = false;   // right after connect() returned: Connecting or already Connected
    bool first_sample_connecting = false;  // Connecting read true on the very first sample after connect() returned
    std::chrono::milliseconds connect_call{0};  // how long the connect() call itself took
    bool connected_early = false;  // Connected read true inside the hold window, before the handshake ended
    bool settled = false;
};

// Connect() the way the router does (async), then poll until the task finishes. set_connected() is
// deliberately not used: it is the synchronous PUT path and never exercises Connecting.
// Connected and Connecting may both read true for an instant at the tail of a connect (the task calls
// set_connected(true) and only then publishes Idle, async_connectable.h run_connection_task), so overlap
// is not asserted. `hold_window` is the stretch in which a fake that holds its handshake guarantees the
// connect is still open: Connected must read false throughout it.
ConnectObservation connect_and_observe(AlpacaDriver& d, std::chrono::milliseconds hold_window = {},
                                       std::chrono::milliseconds budget = std::chrono::seconds(30)) {
    ConnectObservation o;
    const auto call_start = Clock::now();
    d.connect();
    const auto t0 = Clock::now();
    o.connect_call = std::chrono::duration_cast<std::chrono::milliseconds>(t0 - call_start);
    const auto deadline = t0 + budget;
    bool first = true;
    while (Clock::now() < deadline) {
        const bool connecting = d.get_connecting();
        const bool connected = d.get_connected();
        if (first) {
            o.first_sample_in_flight = connecting || connected;
            // Connected is not part of this: a get_connected() that blocked behind the connect
            // (async_connectable.h; no driver does today) would only return once the connect has finished.
            o.first_sample_connecting = connecting;
        }
        first = false;
        if (connecting) o.saw_connecting = true;
        if (connected && Clock::now() - t0 < hold_window) o.connected_early = true;
        if (!connecting) {
            o.settled = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return o;
}

Hosted connected(Hosted hosted) {
    REQUIRE(hosted.driver != nullptr);
    const auto o = connect_and_observe(*hosted.driver);
    REQUIRE(o.settled);
    REQUIRE(hosted.driver->get_connected());
    return hosted;
}

Hosted connected_host(const Tier2Host& h) {
    Hosted hosted = connected(h.connectable(false));
    if (h.after_connect) h.after_connect(hosted);
    return hosted;
}

// Case 1. Connect returns at once; Connecting reads true, then false; Connected reads true only
// after. A connect that fails leaves Connected false and keeps the driver's reason.
[[maybe_unused]] void case_t2_connecting(const Tier2Host& h) {
    // The first connected case of a host in declaration order: a connect that never returns (a driver loop that never
    // ends, #3274) fails here in 120 s instead of hanging the run. A passing host ends in about a second.
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    INFO(h.id << " over " << h.fake_header);
    {
        Hosted hosted = h.connectable(h.can_hold_connect);
        REQUIRE(hosted.driver != nullptr);
        CHECK_FALSE(hosted.driver->get_connected());
        const auto t0 = Clock::now();
        const auto o =
            connect_and_observe(*hosted.driver, h.can_hold_connect ? kHoldWindow : std::chrono::milliseconds{});
        CHECK(o.settled);
        CHECK(o.first_sample_in_flight);
        CHECK(hosted.driver->get_connected());
        CHECK_FALSE(hosted.driver->get_connecting());
        if (!h.can_hold_connect) {
            INFO(h.id << " cannot show Connecting reading true: "
                      << (h.connecting_unobservable != nullptr ? h.connecting_unobservable : "(no reason stated)"));
            REQUIRE(h.connecting_unobservable != nullptr);
            REQUIRE(std::string(h.connecting_unobservable).size() > 0);
        } else {
            INFO("the fake holds the handshake open past the "
                 << kHoldWindow.count() << " ms window: Connecting reads true and Connected false");
            // A synchronous connect cannot pass these: connect() must return before the shortest hold ends, the
            // very first sample must read Connecting true, and Connected stays false for the window.
            CHECK(o.connect_call < kConnectCallBound);
            CHECK(o.first_sample_connecting);
            CHECK(o.saw_connecting);
            // On a row whose get_connected() blocked behind the connect (async_connectable.h; none does today) this
            // check could not fail: that read would only return after the hold. It is load-bearing on every
            // row since the getters are lock-free (red with the holds set to 0).
            CHECK_FALSE(o.connected_early);
        }
        CHECK(Clock::now() - t0 < std::chrono::seconds(30));
    }
    if (!h.failing) {
        INFO(h.id << " cannot host the failed-connect leg: " << h.failing_unavailable);
        REQUIRE(std::string(h.failing_unavailable).size() > 0);
        return;
    }
    Hosted hosted = h.failing();
    REQUIRE(hosted.driver != nullptr);
    const auto o = connect_and_observe(*hosted.driver);
    CHECK(o.settled);
    CHECK_FALSE(hosted.driver->get_connected());
    CHECK_FALSE(hosted.driver->get_connecting());
    const std::string reason = hosted.driver->get_last_connect_error();
    INFO("get_last_connect_error() after a failed connect: '" << reason << "'");
    CHECK_FALSE(reason.empty());
    // A second read returns the same reason (reading does not consume it). Whether a later attempt
    // clears it is not asserted here.
    CHECK(hosted.driver->get_last_connect_error() == reason);
}

// Case 1b (issue #1757 slice 2a). A Disconnect asked while a held connect is still open returns at once, the way the
// router calls it: Connecting still reads true when it returns (the disconnect is queued behind the connect), and then
// Connected and Connecting both settle false. Fourteen drivers used to disconnect synchronously (commit 3ded11bd):
// their disconnect() joined the connect thread and tore down before returning, so it blocked for the rest of the hold
// and Connecting already read false on return.
[[maybe_unused]] void case_t2_disconnect_during_connect(const Tier2Host& h) {
    // A driver worker that never ends (a stream loop that never sees its stop, #3149) leaves the Disconnect's join
    // blocked: the case fails in 120 s instead of hanging the run. A passing host ends in seconds.
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    INFO(h.id << " over " << h.fake_header);
    if (!h.can_hold_connect) {
        INFO(h.id << " cannot hold a connect open: "
                  << (h.connecting_unobservable != nullptr ? h.connecting_unobservable : "(no reason stated)"));
        REQUIRE(h.connecting_unobservable != nullptr);
        REQUIRE(std::string(h.connecting_unobservable).size() > 0);
        return;
    }
    // The row's hold lasts until this case releases it (connect_hold_gate.h), not for a fixed time: a timed hold
    // could end in a scheduler pause before disconnect() ran, and Connecting then read false with a correct driver.
    alpacacore::test::ConnectHoldGate gate;
    Hosted hosted = h.connectable(true);
    REQUIRE(hosted.driver != nullptr);
    AlpacaDriver& d = *hosted.driver;
    d.connect();
    REQUIRE(d.get_connecting());
    // The connect thread is inside the fake's hold, past the driver's cancel points, and stays there until
    // gate.release(): a disconnect recorded earlier would drop the connect at once.
    REQUIRE(gate.wait_entered(kGateEntryBound));
    const auto t0 = Clock::now();
    d.disconnect();
    const auto call = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0);
    const bool connecting_on_return = d.get_connecting();
    gate.release();
    INFO("disconnect() took " << call.count() << " ms; Connecting on return: " << connecting_on_return);
    // A disconnect that waits for the connect waits for the gate's ConnectHoldGate::kCap, so it cannot pass these.
    CHECK(call < kHoldWindow);
    CHECK(connecting_on_return);
    const auto deadline = Clock::now() + std::chrono::seconds(30);
    while (d.get_connecting() && Clock::now() < deadline) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    CHECK_FALSE(d.get_connecting());
    CHECK_FALSE(d.get_connected());
}

// Case 2, telescope rows only. An unset target is InvalidOperation (Master Interfaces 1.0.27, #3921), of
// the asked-too-early kind, which the router logs at DEBUG. remotealpaca passes the upstream's error on without it.
[[maybe_unused]] void case_t2_target_flags(const Tier2Host& h) {
    // Registered over telescope hosts only (kind TEL below); the guard case pins that.
    REQUIRE(h.type == DeviceType::Telescope);
    Hosted hosted = connected_host(h);
    auto& t = dynamic_cast<alpacacore::TelescopeDriver&>(*hosted.driver);
    const auto check_unset = [&](const std::function<void()>& call) {
        try {
            call();
            FAIL_CHECK("an unset target was answered");
        } catch (const alpacacore::AlpacaException& e) {
            CHECK(e.error_code() == err::InvalidOperation);
            CHECK(e.is_asked_too_early() == (std::string_view(h.vendor) != "remotealpaca"));
        }
    };
    check_unset([&] { (void)t.get_target_right_ascension(); });
    check_unset([&] { (void)t.get_target_declination(); });
    check_unset([&] { t.sync_to_target(); });
    t.set_target_right_ascension(5.5);
    CHECK(t.get_target_right_ascension() == 5.5);
    check_unset([&] { (void)t.get_target_declination(); });
    t.set_target_declination(20.25);
    CHECK(t.get_target_right_ascension() == 5.5);
    CHECK(t.get_target_declination() == 20.25);
}

// Case 3. The out-of-range inputs tier 1 probes while disconnected are still InvalidValue when connected.
[[maybe_unused]] void case_t2_invalid_value_connected(const Tier2Host& h) {
    // A probe a driver accepts can start a motion that never returns (an out-of-range axis indexing past a driver's
    // per-axis state, #3274): the case fails in 120 s instead of hanging the run. A passing host ends in seconds.
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Hosted hosted = connected_host(h);
    // Registered only over hosts whose type has probes (kinds TEL, PRB and CAM below); a type without a static
    // out-of-range input states why through invalid_probe_reason_for() in contract_sweep.h, checked by the guard.
    auto probes = invalid_value_probes(*hosted.driver, h.type);
    REQUIRE_FALSE(probes.empty());
    if (h.type == DeviceType::Camera) {
        // #2259: the bounds only the connected camera knows are judged once connected too.
        for (auto&& p : camera_device_probes(*hosted.driver)) probes.push_back(std::move(p));
        probes.push_back(camera_frame_beyond_sensor_probe(*hosted.driver));
    }
    for (const auto& p : probes) check_invalid_value_probe(h.id, ProbeState::Connected, p);
}

// #2468: how long a fake's Park may take to reach AtPark, in real time, and how long one parked probe may take. A row
// with connectable_on_clock steps a FakeTaskClock through its driver's park timers (the ZWO driver holds Slewing for
// 5 s after ":hP#", zwo_telescope_driver.cpp park()), so the bound only stops a park that never lands. Every probe is
// refused before it reaches the wire, so it returns in milliseconds; a probe a driver accepted could start a blocking
// slew, and the bound ends the case there instead of stalling the sweep.
constexpr std::chrono::seconds kParkLandBound{15};
constexpr std::chrono::milliseconds kParkClockStep{250};
constexpr std::chrono::seconds kParkedProbeBound{5};
// #2584: a disconnect on a FakeTaskClock may wait on that clock (the CGX reads its continuity checkpoint with 20 ms
// sleeps inside a 500 ms clock budget, celestron_cgx_telescope_driver.cpp read_stopped_checkpoint()), so the parked
// case steps the clock by this much until the disconnect returns.
constexpr std::chrono::milliseconds kDisconnectClockStep{20};

// Disconnects `driver`, stepping `clock` (when not null) until the disconnect returns.
void disconnect_stepping(alpacacore::AlpacaDriver& driver, alpacacore::test::FakeTaskClock* clock) {
    if (clock == nullptr) {
        static_cast<void>(error_code_of([&] { driver.set_connected(false); }));
        return;
    }
    auto task =
        std::async(std::launch::async, [&driver] { return worker_code_of([&] { driver.set_connected(false); }); });
    while (task.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready) {
        if (clock->wait_for_waiters(1, std::chrono::milliseconds(1))) {
            clock->advance(kDisconnectClockStep);
            (void)clock->wait_for_woken_settled(std::chrono::seconds(2));
        }
    }
    static_cast<void>(task.get());
}

// #2257: the same probes while connected and parked. The case parks the mount itself and waits for AtPark.
[[maybe_unused]] void case_t2_invalid_value_parked(const Tier2Host& h) {
    REQUIRE(h.type == DeviceType::Telescope);
    const char* skip = h.park_unavailable != nullptr ? h.park_unavailable : h.at_park_unreachable;
    if (skip != nullptr) {
        INFO(h.id << " cannot reach AtPark: " << skip);
        CHECK(std::string(skip).size() > 0);
        return;
    }
    // Declared before the Hosted, so the clock outlives the driver that holds it.
    const auto clock = h.connectable_on_clock ? std::make_shared<alpacacore::test::FakeTaskClock>() : nullptr;
    Hosted hosted = clock ? connected(h.connectable_on_clock(*clock)) : connected_host(h);
    // Declared after the Hosted, so on every exit (a failed REQUIRE included) the driver disconnects with the clock
    // stepped before it is destroyed.
    struct Disconnect {
        alpacacore::AlpacaDriver& driver;
        alpacacore::test::FakeTaskClock* clock;
        ~Disconnect() { disconnect_stepping(driver, clock); }
    } disconnect{*hosted.driver, clock.get()};
    auto& t = dynamic_cast<alpacacore::TelescopeDriver&>(*hosted.driver);
    REQUIRE(t.get_can_park());
    t.park();
    const auto deadline = Clock::now() + kParkLandBound;
    while (!t.get_at_park() && Clock::now() < deadline) {
        if (!clock) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        } else if (clock->wait_for_waiters(1, std::chrono::milliseconds(100))) {
            clock->advance(kParkClockStep);
            (void)clock->wait_for_woken_settled(std::chrono::seconds(2));
        }
    }
    REQUIRE(t.get_at_park());
    for (const auto& [name, fn] : invalid_value_probes(t, h.type)) {
        INFO(h.id << " parked " << name);
        auto call = std::async(std::launch::async, [&fn] { return worker_code_of(fn); });
        if (call.wait_for(kParkedProbeBound) != std::future_status::ready) {
            // A disconnect ends whatever the probe started, so the future's join below returns.
            FAIL_CHECK("the probe did not return within " << kParkedProbeBound.count() << " s");
            disconnect_stepping(*hosted.driver, clock.get());
            static_cast<void>(call.get());
            return;
        }
        check_invalid_value_code(h.id, ProbeState::Parked, name, call.get());
    }
}

// Case 4. Connected DeviceState is non-empty and carries TimeStamp (base classes, PR #625).
[[maybe_unused]] void case_t2_device_state_connected(const Tier2Host& h) {
    Hosted hosted = connected_host(h);
    const auto state = hosted.driver->get_device_state();
    CHECK_FALSE(state.empty());
    const bool has_timestamp =
        std::any_of(state.begin(), state.end(), [](const alpacacore::DeviceState& s) { return s.name == "TimeStamp"; });
    CHECK(has_timestamp);
}

// Upper bound for the firmware / SDK-version hooks. They return a cached value without taking the driver
// mutex (alpacadriver.h; decision 0016), so they take microseconds. 100 ms is about three orders above that,
// which a sanitizer build or a loaded CI runner does not reach, and below the shortest per-row handshake
// hold (kSerialBoardHold, 150 ms), so a hook that waits for the handshake exceeds it on every row that holds.
constexpr std::chrono::milliseconds kHookBound{100};

// Firmware and SDK hooks. get_device_firmware() and get_device_sdk_version() are cheap: they return at once while a
// connect is in flight, and never throw while disconnected.
[[maybe_unused]] void case_t2_firmware_sdk_hooks(const Tier2Host& h) {
    INFO(h.id << " over " << h.fake_header);
    {
        Hosted hosted = h.connectable(false);
        REQUIRE(hosted.driver != nullptr);
        CHECK(error_code_of([&] { (void)hosted.driver->get_device_firmware(); }) == 0);
        CHECK(error_code_of([&] { (void)hosted.driver->get_device_sdk_version(); }) == 0);
    }
    Hosted hosted = h.connectable(h.can_hold_connect);
    REQUIRE(hosted.driver != nullptr);
    hosted.driver->connect();
    const auto t0 = Clock::now();
    int fw_code = 0;
    int sdk_code = 0;
    fw_code = error_code_of([&] { (void)hosted.driver->get_device_firmware(); });
    sdk_code = error_code_of([&] { (void)hosted.driver->get_device_sdk_version(); });
    const auto took = Clock::now() - t0;
    // A hook that waited for the handshake leaves Connecting false by the time it returns.
    const bool still_connecting = hosted.driver->get_connecting();
    INFO("both hooks took " << std::chrono::duration_cast<std::chrono::milliseconds>(took).count() << " ms");
    CHECK(fw_code == 0);
    CHECK(sdk_code == 0);
    CHECK(took < kHookBound);
    if (h.can_hold_connect) {
        CHECK(still_connecting);
    } else {
        INFO(h.id << " cannot show Connecting reading true: "
                  << (h.connecting_unobservable != nullptr ? h.connecting_unobservable : "(no reason stated)"));
        REQUIRE(h.connecting_unobservable != nullptr);
        REQUIRE(std::string(h.connecting_unobservable).size() > 0);
    }
    const auto deadline = Clock::now() + std::chrono::seconds(30);
    while (hosted.driver->get_connecting() && Clock::now() < deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    REQUIRE_FALSE(hosted.driver->get_connecting());
}

// Asynchronous initiators, telescope rows only. MoveAxis(axis, 0) and Park are asynchronous initiators: each returns
// well under ConformU's 1 s STANDARD target (AGENTS.md "Telescope Park / MoveAxis(axis, 0)"). MoveAxis runs on one
// connected host and Park on another, so a driver that is parked does not turn the MoveAxis leg into a fast
// InvalidWhileParked throw; each call must also return without throwing.
constexpr std::chrono::milliseconds kInitiatorBound{1000};

[[maybe_unused]] void case_t2_async_initiators(const Tier2Host& h) {
    REQUIRE(h.type == DeviceType::Telescope);
    INFO(h.id << " over " << h.fake_header);
    {
        Hosted hosted = connected_host(h);
        auto& t = dynamic_cast<alpacacore::TelescopeDriver&>(*hosted.driver);
        if (h.move_axis_unavailable != nullptr) {
            INFO(h.id << " cannot answer MoveAxis(axis, 0): " << h.move_axis_unavailable);
            CHECK(std::string(h.move_axis_unavailable).size() > 0);
        } else {
            for (int axis = 0; axis < 3; ++axis) {
                if (!t.get_can_move_axis(axis)) continue;
                INFO("move_axis(" << axis << ", 0)");
                const auto t0 = Clock::now();
                const int code = error_code_of([&] { t.move_axis(axis, 0.0); });
                const auto took = Clock::now() - t0;
                CHECK(code == 0);
                CHECK(took < kInitiatorBound);
            }
        }
    }
    Hosted hosted = connected_host(h);
    auto& t = dynamic_cast<alpacacore::TelescopeDriver&>(*hosted.driver);
    if (h.park_unavailable != nullptr || !t.get_can_park()) {
        INFO(h.id << " cannot park: " << (h.park_unavailable != nullptr ? h.park_unavailable : "(no reason stated)"));
        REQUIRE(h.park_unavailable != nullptr);
        REQUIRE(std::string(h.park_unavailable).size() > 0);
        return;
    }
    if (h.park_waits_for_mount != nullptr) {
        INFO(h.id << " Park still waits for the mount: " << h.park_waits_for_mount);
        CHECK(std::string(h.park_waits_for_mount).size() > 0);
        return;
    }
    const auto t0 = Clock::now();
    const int code = error_code_of([&] { t.park(); });
    const auto took = Clock::now() - t0;
    INFO("park() took " << std::chrono::duration_cast<std::chrono::milliseconds>(took).count() << " ms");
    CHECK(code == 0);
    CHECK(took < kInitiatorBound);
}

// The ASCOM type of each DeviceState member, per device type, from the Platform 7 interface docs: the
// DeviceState section of each interface page at https://ascom-standards.org/newdocs/ (ITelescopeV4,
// ICameraV4, IFocuserV4, IRotatorV4, IFilterWheelV3, ICoverCalibratorV2, ISwitchV3), whose member lists
// the rows below follow. DeviceStateValue holds
// the alternative that goes out as JSON, so the held alternative is what is compared. Only device types with
// a tier-2 host are listed; a new tier-2 device type needs a row here. Switch members carry a switch id
// suffix ("GetSwitch3"), stripped before the lookup.
enum class StateType { Bool, Int, Double, String };

const char* state_type_name(StateType t) {
    switch (t) {
        case StateType::Bool:
            return "bool";
        case StateType::Int:
            return "std::int32_t";
        case StateType::Double:
            return "double";
        case StateType::String:
            return "std::string";
    }
    return "?";
}

bool state_value_has_type(const alpacacore::DeviceStateValue& v, StateType t) {
    switch (t) {
        case StateType::Bool:
            return std::holds_alternative<bool>(v);
        case StateType::Int:
            return std::holds_alternative<std::int32_t>(v);
        case StateType::Double:
            return std::holds_alternative<double>(v);
        case StateType::String:
            return std::holds_alternative<std::string>(v);
    }
    return false;
}

const std::map<std::string, StateType>* ascom_device_state_types(DeviceType type) {
    using T = StateType;
    static const std::map<DeviceType, std::map<std::string, StateType>> table = {
        {DeviceType::Camera,
         {{"CameraState", T::Int},
          {"CCDTemperature", T::Double},
          {"CoolerPower", T::Double},
          {"HeatSinkTemperature", T::Double},
          {"ImageReady", T::Bool},
          {"IsPulseGuiding", T::Bool},
          {"PercentCompleted", T::Int},
          {"TimeStamp", T::String}}},
        {DeviceType::Telescope,
         {{"Altitude", T::Double},
          {"AtHome", T::Bool},
          {"AtPark", T::Bool},
          {"Azimuth", T::Double},
          {"Declination", T::Double},
          {"IsPulseGuiding", T::Bool},
          {"RightAscension", T::Double},
          {"SideOfPier", T::Int},
          {"SiderealTime", T::Double},
          {"Slewing", T::Bool},
          {"Tracking", T::Bool},
          {"UTCDate", T::String},
          {"TimeStamp", T::String}}},
        {DeviceType::Focuser,
         {{"IsMoving", T::Bool}, {"Position", T::Int}, {"Temperature", T::Double}, {"TimeStamp", T::String}}},
        {DeviceType::ObservingConditions,
         {{"CloudCover", T::Double},
          {"DewPoint", T::Double},
          {"Humidity", T::Double},
          {"Pressure", T::Double},
          {"RainRate", T::Double},
          {"SkyBrightness", T::Double},
          {"SkyQuality", T::Double},
          {"SkyTemperature", T::Double},
          {"StarFWHM", T::Double},
          {"Temperature", T::Double},
          {"WindDirection", T::Double},
          {"WindGust", T::Double},
          {"WindSpeed", T::Double},
          {"TimeStamp", T::String}}},
        {DeviceType::Rotator,
         {{"IsMoving", T::Bool}, {"MechanicalPosition", T::Double}, {"Position", T::Double}, {"TimeStamp", T::String}}},
        {DeviceType::FilterWheel, {{"Position", T::Int}, {"TimeStamp", T::String}}},
        {DeviceType::SafetyMonitor, {{"IsSafe", T::Bool}, {"TimeStamp", T::String}}},
        {DeviceType::Dome,
         {{"Altitude", T::Double},
          {"AtHome", T::Bool},
          {"AtPark", T::Bool},
          {"Azimuth", T::Double},
          {"ShutterStatus", T::Int},
          {"Slewing", T::Bool},
          {"TimeStamp", T::String}}},
        {DeviceType::CoverCalibrator,
         {{"Brightness", T::Int},
          {"CalibratorState", T::Int},
          {"CalibratorChanging", T::Bool},
          {"CoverState", T::Int},
          {"CoverMoving", T::Bool},
          {"TimeStamp", T::String}}},
        {DeviceType::Switch,
         {{"GetSwitch", T::Bool},
          {"GetSwitchValue", T::Double},
          {"StateChangeComplete", T::Bool},
          {"TimeStamp", T::String}}},
    };
    const auto it = table.find(type);
    return it == table.end() ? nullptr : &it->second;
}

// Case 4b. Every connected DeviceState entry carries the ASCOM member's JSON type (an integer member emitted as
// a double reaches the client as "0.0", which ConformU cannot coerce), and a member the table does not know
// for the device type fails, so a new member needs a type entry above.
[[maybe_unused]] void case_t2_device_state_value_types(const Tier2Host& h) {
    Hosted hosted = connected_host(h);
    const auto* members = ascom_device_state_types(h.type);
    REQUIRE(members != nullptr);
    const auto state = hosted.driver->get_device_state();
    REQUIRE_FALSE(state.empty());
    for (const auto& entry : state) {
        INFO(h.id << " " << entry.name);
        std::string key = entry.name;
        if (h.type == DeviceType::Switch) {
            while (!key.empty() && std::isdigit(static_cast<unsigned char>(key.back()))) {
                key.pop_back();
            }
        }
        const auto it = members->find(key);
        REQUIRE(it != members->end());
        INFO("expected " << state_type_name(it->second));
        CHECK(state_value_has_type(entry.value, it->second));
    }
}

// Case 5, camera rows only. ImageArray before any exposure is the ICameraV4 InvalidOperation, flagged
// asked_too_early so the router logs it at DEBUG rather than ERROR (issue #1167).
[[maybe_unused]] void case_t2_image_array_asked_too_early(const Tier2Host& h) {
    // Registered over camera hosts only (kind CAM below); the guard case pins that.
    REQUIRE(h.type == DeviceType::Camera);
    Hosted hosted = connected_host(h);
    auto& camera = dynamic_cast<alpacacore::CameraDriver&>(*hosted.driver);
    bool thrown = false;
    try {
        (void)camera.get_image_array();
    } catch (const alpacacore::AlpacaException& e) {
        thrown = true;
        INFO(h.id << " ImageArray before any exposure: '" << e.what() << "'");
        CHECK(e.error_code() == err::InvalidOperation);
        CHECK(e.is_asked_too_early());
    }
    CHECK(thrown);
}

// Case 6, camera rows only. LastExposureDuration and LastExposureStartTime before any successful image are the
// ICameraV4 InvalidOperation, not ValueNotSet (issue #1477); while disconnected they raise NotConnected.
[[maybe_unused]] void case_t2_last_exposure_before_image(const Tier2Host& h) {
    REQUIRE(h.type == DeviceType::Camera);
    {
        // Disconnected: NotConnected wins over the no-image InvalidOperation.
        Hosted down = h.connectable(false);
        REQUIRE(down.driver != nullptr);
        auto& cam = dynamic_cast<alpacacore::CameraDriver&>(*down.driver);
        INFO(h.id << " LastExposure* while disconnected");
        alpacacore::test::require_error_code([&] { (void)cam.get_last_exposure_duration(); }, err::NotConnected);
        alpacacore::test::require_error_code([&] { (void)cam.get_last_exposure_start_time(); }, err::NotConnected);
    }
    Hosted hosted = connected_host(h);
    INFO(h.id << " LastExposure* before any exposure");
    alpacacore::test::require_last_exposure_unset(dynamic_cast<alpacacore::CameraDriver&>(*hosted.driver));
}

// #3911, camera rows only: SensorName is the sensor's part, or empty when it is not known (ICameraV4). The camera's
// model is neither, so a name that is part of Name (brand and model) is refused.
[[maybe_unused]] void case_t2_sensor_name_is_not_the_model(const Tier2Host& h) {
    REQUIRE(h.type == DeviceType::Camera);
    INFO(h.id << " over " << h.fake_header);
    Hosted hosted = connected_host(h);
    const std::string sensor = dynamic_cast<alpacacore::CameraDriver&>(*hosted.driver).get_sensor_name();
    const std::string name = hosted.driver->get_name();
    CAPTURE(sensor, name);
    CHECK((sensor.empty() || name.find(sensor) == std::string::npos));
}

// #4019, camera rows only: the sensor, frame and readout mode reads are NotConnected before a Connect, while one runs
// and after a Disconnect, and answer while connected. ReadoutMode, BinX and BinY are also NotConnected to write, with a
// value every camera takes, so a camera with one mode or one bin does not report success for a write it dropped.
[[maybe_unused]] void case_t2_static_reads_need_a_connection(const Tier2Host& h) {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    REQUIRE(h.type == DeviceType::Camera);
    INFO(h.id << " over " << h.fake_header);
    alpacacore::test::ConnectHoldGate gate;
    Hosted hosted = h.connectable(h.can_hold_connect);
    REQUIRE(hosted.driver != nullptr);
    auto& c = dynamic_cast<alpacacore::CameraDriver&>(*hosted.driver);
    const auto check_refused = [&c](const char* when) {
        INFO(when);
        alpacacore::test::check_camera_static_reads_not_connected(c);
        CHECK(error_code_of([&c] { c.set_readout_mode(0); }) == err::NotConnected);
        CHECK(error_code_of([&c] { c.set_bin_x(1); }) == err::NotConnected);
        CHECK(error_code_of([&c] { c.set_bin_y(1); }) == err::NotConnected);
    };
    check_refused("before the first Connect");
    c.connect();
    if (h.can_hold_connect) {
        REQUIRE(gate.wait_entered(kGateEntryBound));
        const auto t0 = Clock::now();
        check_refused("during a Connect");
        // A read that waits for the connect waits for the gate's ConnectHoldGate::kCap.
        CHECK(Clock::now() - t0 < alpacacore::test::ConnectHoldGate::kCap / 2);
        CHECK(c.get_connecting());
    }
    gate.release();
    REQUIRE(alpacacore::test::wait_until([&] { return !c.get_connecting(); }));
    REQUIRE(c.get_connected());
    for (const auto& r : alpacacore::test::camera_static_reads(c)) {
        INFO(r.name << " while connected");
        CHECK(error_code_of(r.read) == 0);
    }
    c.set_connected(false);
    REQUIRE_FALSE(c.get_connected());
    check_refused("after a Disconnect");
}

// #3922, camera rows only: IsPulseGuiding follows CanPulseGuide (ICameraV4). Where it is false the read is
// PropertyNotImplemented and DeviceState has no entry; where it is true an idle camera reads false in both.
[[maybe_unused]] void case_t2_is_pulse_guiding_follows_can(const Tier2Host& h) {
    REQUIRE(h.type == DeviceType::Camera);
    INFO(h.id << " over " << h.fake_header);
    Hosted hosted = connected_host(h);
    auto& c = dynamic_cast<alpacacore::CameraDriver&>(*hosted.driver);
    const bool can = c.get_can_pulse_guide();
    bool guiding = true;
    const int code = error_code_of([&] { guiding = c.get_is_pulse_guiding(); });
    const auto state = c.get_device_state();
    const bool in_state =
        std::any_of(state.begin(), state.end(), [](const auto& s) { return s.name == "IsPulseGuiding"; });
    CAPTURE(can, code);
    CHECK(code == (can ? 0 : err::PropertyNotImplemented));
    if (can) CHECK_FALSE(guiding);
    CHECK(in_state == can);
}

// #3839, camera rows only: geometry is the next exposure's setting. After an exposure, a Bin, NumX, NumY, StartX or
// StartY write leaves ImageReady, ImageArray (at the dimensions it was taken with) and LastExposure* as they were.
[[maybe_unused]] void case_t2_geometry_keeps_the_image(const Tier2Host& h) {
    REQUIRE(h.type == DeviceType::Camera);
    INFO(h.id << " over " << h.fake_header);
    Hosted hosted = connected_host(h);
    auto& c = dynamic_cast<alpacacore::CameraDriver&>(*hosted.driver);
    // A subframe, so that every write below can change its value and stay on the sensor.
    const int width = std::min(16, c.get_camera_x_size());
    const int height = std::min(8, c.get_camera_y_size());
    c.set_num_x(width);
    c.set_num_y(height);
    const double seconds = std::clamp(0.01, c.get_exposure_min(), c.get_exposure_max());
    if (h.expose) {
        h.expose(hosted, seconds);
    } else {
        c.start_exposure(seconds, true);
    }
    REQUIRE(alpacacore::test::wait_until([&] { return c.get_image_ready(); }));
    // A write before the first ImageArray read: a driver that built the image from the current NumX would fail here.
    REQUIRE(error_code_of([&] { c.set_num_x(width / 2); }) == 0);
    REQUIRE(c.get_image_ready());
    const auto image = c.get_image_array();
    const double duration = c.get_last_exposure_duration();
    // The start time, or the error code of a camera that has none (the iGuider).
    const auto read_start = [&c] {
        std::chrono::system_clock::time_point at{};
        const int code = error_code_of([&] { at = c.get_last_exposure_start_time(); });
        return std::pair(code, at);
    };
    const auto start = read_start();
    REQUIRE(image.width == width);
    REQUIRE(image.height == height);

    struct Write {
        const char* name;
        std::function<void()> write;
    };
    std::vector<Write> writes = {
        {"NumX", [&] { c.set_num_x(width); }},
        {"NumY", [&] { c.set_num_y(height / 2); }},
        {"StartX", [&] { c.set_start_x(width / 2); }},
        {"StartY", [&] { c.set_start_y(height / 2); }},
    };
    if (c.get_max_bin_x() >= 2) {  // a camera with bin 1 only has no other bin to change to
        writes.push_back({"BinX", [&c] { c.set_bin_x(2); }});
        writes.push_back({"BinY", [&c] { c.set_bin_y(c.get_can_asymmetric_bin() ? 2 : 1); }});
    }
    for (const auto& w : writes) {
        INFO("after a " << w.name << " write");
        REQUIRE(error_code_of(w.write) == 0);
        REQUIRE(c.get_image_ready());
        const auto now = c.get_image_array();
        CHECK(now.rank == image.rank);
        CHECK(now.width == image.width);
        CHECK(now.height == image.height);
        CHECK((now.data == image.data));  // extra parentheses: a mismatch must not print a whole frame
        CHECK(c.get_last_exposure_duration() == duration);
        CHECK((read_start() == start));
    }
}

template <class Fake, class Make>
Hosted host_over(std::shared_ptr<Fake> fake, Make make) {
    Hosted hosted;
    hosted.driver = make(*fake);
    hosted.fake = std::move(fake);
    return hosted;
}

// A loopback endpoint nothing else can take for the length of a failed-connect leg. The old recipe
// destroyed a fake server and connected to its port, which another process (ctest -j) could bind in
// between. This socket stays bound for the lifetime of the Hosted value: a TCP one never listens, so a
// connect is refused; a UDP one never replies, so the exchange times out.
class HeldPort {
public:
    explicit HeldPort(int sock_type) {
        fd_ = ::socket(AF_INET, sock_type, 0);
        REQUIRE(fd_ >= 0);
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = 0;
        REQUIRE(::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
        socklen_t len = sizeof(addr);
        REQUIRE(::getsockname(fd_, reinterpret_cast<sockaddr*>(&addr), &len) == 0);
        port_ = ntohs(addr.sin_port);
    }
    ~HeldPort() {
        if (fd_ >= 0) ::close(fd_);
    }
    HeldPort(const HeldPort&) = delete;
    HeldPort& operator=(const HeldPort&) = delete;
    int port() const { return port_; }

private:
    int fd_ = -1;
    int port_ = 0;
};

template <class Make>
Hosted host_over_held_port(int sock_type, Make make) {
    auto held = std::make_shared<HeldPort>(sock_type);
    Hosted hosted;
    hosted.driver = make(held->port());
    hosted.fake = held;
    return hosted;
}

// A serial device path that does not exist: the connect fails at open().
constexpr const char* kAbsentPort = "/dev/alpacacore-contract-sweep-absent";

#if defined(ALPACACORE_ENABLE_ZWO) || defined(ALPACACORE_ENABLE_CELESTRON) || defined(ALPACACORE_ENABLE_SYNSCAN) || \
    defined(ALPACACORE_ENABLE_ONSTEP)
// FakeMountServer rows share one shape: a loopback endpoint on the fake for the connect, and a held,
// never-listening loopback port for the failed connect.
// The fake behind a FakeMountServer row's Hosted: while `silent` is set the responder answers nothing, as a mount
// that hangs with the socket open (tier 3).
struct MountServerHold {
    std::shared_ptr<std::atomic<bool>> silent = std::make_shared<std::atomic<bool>>(false);
    std::shared_ptr<alpacacore::test::FakeMountServer> server;
};

// A FakeMountServer row's driver factory, `Over(port, hold, clock)`, on the default task clock (tier 2).
template <auto Over>
std::unique_ptr<AlpacaDriver> on_default_clock(int port, bool hold) {
    return Over(port, hold, alpacacore::util::default_task_clock());
}

template <class MakeDriver>
Tier2Host mount_server_host(const char* id, const char* vendor, const char* registry_id,
                            alpacacore::test::FakeMountServer::Responder responder, MakeDriver make) {
    Tier2Host h{id, vendor, "telescope", "fake_mount_server.h", DeviceType::Telescope, registry_id, {}, false, {}, ""};
    h.can_hold_connect = true;
    // FakeMountServer::Responder (fake_mount_server.h) runs before every reply, so a responder that sleeps on
    // the first chunk holds the connect with no fake change. The driver's reply timeout is raised for the
    // hold case (make(port, hold)) so the held reply is late, not lost.
    h.connectable = [responder, make](bool hold) {
        auto first = std::make_shared<std::atomic<bool>>(hold);
        auto fake = std::make_shared<MountServerHold>();
        auto held = [responder, first, silent = fake->silent](const std::string& chunk) {
            if (silent->load()) return std::string();
            if (first->exchange(false)) alpacacore::test::connect_hold(kHold);
            return responder(chunk);
        };
        fake->server = std::make_shared<alpacacore::test::FakeMountServer>(held);
        REQUIRE(fake->server->ok());
        Hosted hosted;
        hosted.driver = make(fake->server->port(), hold);
        hosted.fake = fake;
        return hosted;
    };
    h.failing = [make]() { return host_over_held_port(SOCK_STREAM, [make](int port) { return make(port, false); }); };
    return h;
}

// A FakeMountServer row on the default clock, with connectable_on_clock building `Over(port, false, clock)` on the
// caller's clock over the same responder.
template <auto Over>
Tier2Host mount_server_host_on_clock(const char* id, const char* vendor,
                                     alpacacore::test::FakeMountServer::Responder r) {
    Tier2Host h = mount_server_host(id, vendor, id, r, on_default_clock<Over>);
    h.connectable_on_clock = [id, vendor, r](alpacacore::util::TaskClock& clock) {
        return mount_server_host(id, vendor, id, r, [&clock](int port, bool hold) { return Over(port, hold, clock); })
            .connectable(false);
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_ZWO
std::unique_ptr<AlpacaDriver> zwo_telescope_over(int port, bool hold, alpacacore::util::TaskClock& clock) {
    namespace zwo = alpacacore::vendor::zwo;
    zwo::ConnectionInfo info;
    info.type = zwo::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = hold ? kHeldReplyTimeoutMs : 250;
    return zwo::create_zwo_telescope(0, info, clock);
}

// Recipe of test_zwo_concurrency_stress.cpp: LX200 replies, tracking reported on.
// Knob, no fake change: the responder also accepts :Sr/:Sd so the target setters succeed, and once it has seen
// ":hP#" its ":Gps#" answers 2 (park completed), so a Park lands (#2468); the parked case steps the driver's 5 s
// slew hold and park settle on a FakeTaskClock (connectable_on_clock).
Tier2Host tier2_host_zwo_telescope() {
    return mount_server_host_on_clock<zwo_telescope_over>(
        "zwo_telescope", "zwo",
        [parked = std::make_shared<std::atomic<bool>>(false)](const std::string& chunk) -> std::string {
            if (chunk.find(":hP#") != std::string::npos) parked->store(true);
            if (chunk.find(":Gps#") != std::string::npos) return parked->load() ? "2#" : "0#";
            if (chunk.find(":GVP#") != std::string::npos) return "AM5#";
            if (chunk.find(":GMA#") != std::string::npos) return "012345ABCDEF#";
            if (chunk.find(":GU#") != std::string::npos) return "NG#";
            if (chunk.find(":GR#") != std::string::npos) return "12:00:00#";
            if (chunk.find(":GD#") != std::string::npos) return "+45*00:00#";
            // Tracking on, and the target setters (:Sr, :Sd) accepted; "0#" would make the driver report
            // "ZWO mount rejected target RA".
            return (chunk.find(":GAT") != std::string::npos || chunk.find(":Sr") != std::string::npos ||
                    chunk.find(":Sd") != std::string::npos)
                       ? "1#"
                       : "0#";
        });
}

Tier2Host tier2_host_zwo_camera() {
    Tier2Host h{"zwo_camera", "zwo", "camera", "fake_zwo_sdk.h", DeviceType::Camera, "zwo_camera", {}, true, {}, ""};
    h.connectable = [](bool hold) {
        auto sdk = std::make_shared<alpacacore::test::FakeZWOSDK>();
        if (hold) {
            sdk->before_call = [](const std::string& name) {
                if (name == "open_camera") alpacacore::test::connect_hold(kHold);
            };
        }
        return host_over(sdk, [](alpacacore::test::FakeZWOSDK& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::zwo::create_zwo_camera(0, fake.camera.camera_id, fake);
        });
    };
    h.failing = []() {
        auto sdk = std::make_shared<alpacacore::test::FakeZWOSDK>();
        sdk->fail_open = true;
        return host_over(sdk, [](alpacacore::test::FakeZWOSDK& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::zwo::create_zwo_camera(0, fake.camera.camera_id, fake);
        });
    };
    return h;
}

// The EFW, EAF and CAA fakes share one recipe: open_delay holds the connect open, fail_open fails it.
Tier2Host tier2_host_zwo_filterwheel() {
    Tier2Host h{"zwo_filterwheel",
                "zwo",
                "filterwheel",
                "fake_zwo_efw_sdk.h",
                DeviceType::FilterWheel,
                "zwo_filterwheel",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto sdk = std::make_shared<alpacacore::test::FakeZWOEFWSDK>();
        if (hold) sdk->open_delay = kHold;
        return host_over(sdk, [](alpacacore::test::FakeZWOEFWSDK& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, fake.id, fake);
        });
    };
    h.failing = []() {
        auto sdk = std::make_shared<alpacacore::test::FakeZWOEFWSDK>();
        sdk->fail_open = true;
        return host_over(sdk, [](alpacacore::test::FakeZWOEFWSDK& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, fake.id, fake);
        });
    };
    return h;
}

Tier2Host tier2_host_zwo_focuser() {
    Tier2Host h{"zwo_focuser", "zwo", "focuser", "fake_zwo_eaf_sdk.h", DeviceType::Focuser, "zwo_focuser", {},
                true,          {},    ""};
    h.connectable = [](bool hold) {
        auto sdk = std::make_shared<alpacacore::test::FakeZWOEAFSDK>();
        if (hold) sdk->open_delay = kHold;
        return host_over(sdk, [](alpacacore::test::FakeZWOEAFSDK& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, fake.id, fake);
        });
    };
    h.failing = []() {
        auto sdk = std::make_shared<alpacacore::test::FakeZWOEAFSDK>();
        sdk->fail_open = true;
        return host_over(sdk, [](alpacacore::test::FakeZWOEAFSDK& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::zwo::create_zwo_eaf_focuser(0, fake.id, fake);
        });
    };
    return h;
}

Tier2Host tier2_host_zwo_rotator() {
    Tier2Host h{"zwo_rotator", "zwo", "rotator", "fake_zwo_caa_sdk.h", DeviceType::Rotator, "zwo_rotator", {},
                true,          {},    ""};
    h.connectable = [](bool hold) {
        auto sdk = std::make_shared<alpacacore::test::FakeZWOCAASDK>();
        if (hold) sdk->open_delay = kHold;
        return host_over(sdk, [](alpacacore::test::FakeZWOCAASDK& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::zwo::create_zwo_caa_rotator(0, fake.id, fake);
        });
    };
    h.failing = []() {
        auto sdk = std::make_shared<alpacacore::test::FakeZWOCAASDK>();
        sdk->fail_open = true;
        return host_over(sdk, [](alpacacore::test::FakeZWOCAASDK& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::zwo::create_zwo_caa_rotator(0, fake.id, fake);
        });
    };
    return h;
}
// The dew heater of the fake camera (FakeZWOSDK's AntiDewHeater control) through ZWOSdkDewHeaterSdk: a before_call
// hook on open_camera holds the connect open, fail_open fails it. The fake and the seam live in one holder, because
// the driver keeps a reference to the seam and the seam one to the fake.
struct ZwoDewHold {
    alpacacore::test::FakeZWOSDK fake;
    alpacacore::vendor::zwo::ZWOSdkDewHeaterSdk sdk{fake};
};

Tier2Host tier2_host_zwo_switch() {
    Tier2Host h{"zwo_switch", "zwo", "switch", "fake_zwo_sdk.h", DeviceType::Switch, "zwo_switch", {}, true, {}, ""};
    const auto make = [](ZwoDewHold& s) -> std::unique_ptr<AlpacaDriver> {
        return alpacacore::vendor::zwo::create_zwo_dew_heater_switch_by_index(0, 0, s.sdk);
    };
    h.connectable = [make](bool hold) {
        auto dew = std::make_shared<ZwoDewHold>();
        if (hold) {
            dew->fake.before_call = [](const std::string& name) {
                if (name == "open_camera") alpacacore::test::connect_hold(kHold);
            };
        }
        return host_over(dew, make);
    };
    h.failing = [make]() {
        auto dew = std::make_shared<ZwoDewHold>();
        dew->fake.fail_open = true;
        return host_over(dew, make);
    };
    return h;
}

// The ASIAIR Pro over the process-wide libgpiod stub chip (fake_zwo_asiair_gpiod.h): the request hold keeps the
// connect open; a chip that does not exist fails it in the real gpiod_chip_open(). The holder boots every line high
// and clears the hold when the host ends.
struct AsiairStubChip {
    explicit AsiairStubChip(std::chrono::milliseconds hold) {
        alpacacore::test::stub_reset_levels(1);
        alpacacore::test::stub_set_request_hold(hold);
    }
    ~AsiairStubChip() { alpacacore::test::stub_set_request_hold(std::chrono::milliseconds(0)); }
    AsiairStubChip(const AsiairStubChip&) = delete;
    AsiairStubChip& operator=(const AsiairStubChip&) = delete;
};

Tier2Host tier2_host_zwo_switch_asiair() {
    Tier2Host h{"zwo_switch_asiair",
                "zwo",
                "switch",
                "fake_zwo_asiair_gpiod.h",
                DeviceType::Switch,
                "zwo_switch_asiair",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto chip = std::make_shared<AsiairStubChip>(hold ? kHold : std::chrono::milliseconds(0));
        return host_over(chip, [](AsiairStubChip&) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::zwo::create_zwo_asiair_switch(0, alpacacore::test::stub_asiair_pro_config());
        });
    };
    h.failing = []() {
        auto config = alpacacore::vendor::zwo::default_asiair_pro_config();
        config.gpio_chip_path = "/dev/gpiochip-asiair-absent";
        Hosted hosted;
        hosted.driver = alpacacore::vendor::zwo::create_zwo_asiair_switch(0, config);
        return hosted;
    };
    return h;
}

// The ASIAIR Plus (RK3568) over the ioctl stub playing pwm_gpio_compat (fake_zwo_asiair_plus_ioctl.h); a device that
// does not exist fails the connect. A compat open() reads each port with GET_LEVEL (#3567), and the stub holds the
// first read, so Connecting is observable.
Tier2Host tier2_host_zwo_switch_asiair_plus() {
    Tier2Host h{"zwo_switch_asiair_plus",
                "zwo",
                "switch",
                "fake_zwo_asiair_plus_ioctl.h",
                DeviceType::Switch,
                "zwo_switch_asiair_plus",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto device = std::make_shared<alpacacore::test::StubDeviceFile>(alpacacore::test::compat_device());
        alpacacore::test::ioctl_stub().get_level_hold_ms.store(hold ? kHold.count() : 0);
        return host_over(device, [](const alpacacore::test::StubDeviceFile& f) -> std::unique_ptr<AlpacaDriver> {
            auto config = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
            config.device_path = f.path;
            return alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, config, f.sysfs_root());
        });
    };
    h.failing = []() {
        auto config = alpacacore::vendor::zwo::default_asiair_plus_rk3568_config();
        config.device_path = "/dev/pwm-gpio-misc-absent";
        Hosted hosted;
        hosted.driver = alpacacore::vendor::zwo::create_zwo_asiair_plus_switch(0, config);
        return hosted;
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_CELESTRON
std::unique_ptr<AlpacaDriver> celestron_telescope_over(int port, bool hold, alpacacore::util::TaskClock& clock) {
    namespace cel = alpacacore::vendor::celestron;
    cel::ConnectionInfo info;
    info.type = cel::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = hold ? kHeldReplyTimeoutMs : 50;
    return cel::create_celestron_telescope_with_site(0, info, std::nullopt, std::nullopt, std::nullopt, std::nullopt,
                                                     cel::CelestronAlignmentSetting::Auto, clock);
}

// Recipe of test_celestron_concurrency_stress.cpp: a position-pair sized reply ends every read at once.
Tier2Host tier2_host_celestron_telescope() {
    Tier2Host h = mount_server_host(
        "celestron_telescope", "celestron", "celestron_telescope",
        [](const std::string&) { return std::string("00000000,00000000#"); },
        on_default_clock<celestron_telescope_over>);
    h.move_axis_unavailable =
        "the fixed-reply responder does not answer the variable-rate axis frame, so move_axis() times out and "
        "throws (fake_mount_server.h, celestron_protocol_wrapper move_axis_variable_rate)";
    h.park_unavailable =
        "the fixed-reply responder does not answer the park command, so park() times out after the 50 ms reply timeout "
        "and throws (fake_mount_server.h)";
    return h;
}

Tier2Host tier2_host_celestron_cgx_telescope() {
    namespace cel = alpacacore::vendor::celestron;
    auto fake = std::make_shared<alpacacore::test::FakeCelestronCgxMount>();
    fake->set_auto_complete_motions(true);  // #2468: a home search lands at once, so a Park reaches AtPark
    const auto make_on = [fake](int device_number,
                                alpacacore::util::TaskClock& clock) -> std::unique_ptr<AlpacaDriver> {
        cel::CelestronCgxConnectionInfo info;
        info.port_path = fake->slave_path();
        info.site_latitude_degrees = 45.0;
        info.site_longitude_degrees = -75.0;
        return cel::create_celestron_cgx_telescope(device_number, info, clock);
    };
    const auto make = [make_on](int device_number) {
        return make_on(device_number, alpacacore::util::default_task_clock());
    };
    Tier2Host host{
        "celestron_telescope_cgx",
        "celestron",
        "telescope",
        "fake_celestron_cgx_mount.h",
        DeviceType::Telescope,
        "celestron_telescope_cgx",
        [fake, make](bool) -> Hosted { return {fake, make(0)}; },
        false,
        [fake, make]() -> Hosted {
            fake->corrupt_next_reply_checksum();
            return {fake, make(0)};
        },
        "",
        "Firmware replies are immediate; Connecting may complete before its first poll (fake protocol timing)"};
    // #2584: the parked case runs on a FakeTaskClock, so a clock wait added to the Park body cannot fall back to
    // real time.
    host.connectable_on_clock = [fake, make_on](alpacacore::util::TaskClock& clock) -> Hosted {
        return {fake, make_on(0, clock)};
    };
    return host;
}

// The CGX over FakeCelestronAuxTcpAdapter, the loopback SkyPortal WiFi adapter (recipe of
// test_celestron_cgx_tcp_driver.cpp). The adapter serves one client at a time, as the driver's endpoint claim does.
Tier2Host tier2_host_celestron_cgx_tcp_telescope() {
    namespace cel = alpacacore::vendor::celestron;
    using alpacacore::test::FakeCelestronAuxTcpAdapter;
    const auto make_on = [](const FakeCelestronAuxTcpAdapter& adapter, int device_number,
                            alpacacore::util::TaskClock& clock) -> std::unique_ptr<AlpacaDriver> {
        cel::CelestronCgxConnectionInfo info;
        info.host = "127.0.0.1";
        info.tcp_port = adapter.port();
        info.site_latitude_degrees = 45.0;
        info.site_longitude_degrees = -75.0;
        return cel::create_celestron_cgx_telescope(device_number, info, clock);
    };
    const auto make = [make_on](const FakeCelestronAuxTcpAdapter& adapter, int device_number) {
        return make_on(adapter, device_number, alpacacore::util::default_task_clock());
    };
    auto adapter = std::make_shared<FakeCelestronAuxTcpAdapter>();
    Tier2Host host{"celestron_telescope_cgx_tcp",
                   "celestron",
                   "telescope",
                   "fake_celestron_aux_tcp_adapter.h",
                   DeviceType::Telescope,
                   "celestron_telescope_cgx_tcp",
                   [adapter, make](bool) -> Hosted { return {adapter, make(*adapter, 0)}; },
                   false,
                   [make]() -> Hosted {
                       // The adapter closes the connection instead of answering the first identity query: a lost link.
                       auto closing = std::make_shared<FakeCelestronAuxTcpAdapter>();
                       closing->script(0x10, 0xfe, 1, FakeCelestronAuxTcpAdapter::Fault::Close);
                       return {closing, make(*closing, 0)};
                   },
                   "",
                   "The adapter answers at once; the connect's 200 ms backlog drain may end before the first poll "
                   "(fake_celestron_aux_tcp_adapter.h)"};
    // #2584: as the USB row, the parked case runs on a FakeTaskClock.
    host.connectable_on_clock = [adapter, make_on](alpacacore::util::TaskClock& clock) -> Hosted {
        return {adapter, make_on(*adapter, 0, clock)};
    };
    return host;
}

// FakeCelestronFocuser over a pty (recipe of test_celestron_focuser.cpp, issue #896).
Tier2Host tier2_host_celestron_focuser() {
    Tier2Host h{"celestron_focuser",
                "celestron",
                "focuser",
                "fake_celestron_focuser.h",
                DeviceType::Focuser,
                "celestron_focuser",
                {},
                false,
                {},
                "",
                "The fake answers every AUX frame at once and has no hold knob; Connecting may complete before "
                "its first poll (fake_celestron_focuser.h)"};
    h.connectable = [](bool) {
        auto fake = std::make_shared<alpacacore::test::FakeCelestronFocuser>();
        return host_over(fake, [](const alpacacore::test::FakeCelestronFocuser& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::celestron::create_celestron_focuser(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::celestron::create_celestron_focuser(0, kAbsentPort);
        return hosted;
    };
    return h;
}

// FakeCelestronDewHeater over a pty (recipe of test_celestron_dew_heater_switch.cpp). The hold gates the connect's
// first exchange (GET_VERSION, 0xFE) and opens it after connect_hold(kDewHeaterHold), a connect_hold() site: while a
// ConnectHoldGate is alive it waits for the case's release (connect_hold_gate.h).
struct DewHeaterHeldFake {
    std::shared_ptr<alpacacore::test::FakeCelestronDewHeater> fake =
        std::make_shared<alpacacore::test::FakeCelestronDewHeater>();
    std::thread opener;
    DewHeaterHeldFake() = default;
    DewHeaterHeldFake(const DewHeaterHeldFake&) = delete;
    DewHeaterHeldFake& operator=(const DewHeaterHeldFake&) = delete;
    ~DewHeaterHeldFake() {
        if (opener.joinable()) opener.join();
    }
};

Tier2Host tier2_host_celestron_switch() {
    Tier2Host h{"celestron_switch",
                "celestron",
                "switch",
                "fake_celestron_dew_heater.h",
                DeviceType::Switch,
                "celestron_switch",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto held = std::make_shared<DewHeaterHeldFake>();
        if (hold) {
            held->fake->gate_next(0xFE);
            held->opener = std::thread([fake = held->fake.get()] {
                if (!fake->wait_gate_reached(kGateEntryBound)) return;
                alpacacore::test::connect_hold(kDewHeaterHold);
                fake->release_gate();
            });
        }
        Hosted hosted;
        hosted.driver = alpacacore::vendor::celestron::create_celestron_dew_heater_switch(0, held->fake->slave_path());
        hosted.fake = held;
        return hosted;
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::celestron::create_celestron_dew_heater_switch(0, kAbsentPort);
        return hosted;
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_SYNSCAN
std::unique_ptr<AlpacaDriver> synscan_telescope_over(int port, bool hold, alpacacore::util::TaskClock& clock) {
    namespace syn = alpacacore::vendor::synscan;
    syn::ConnectionInfo info;
    info.type = syn::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = hold ? kHeldReplyTimeoutMs : 50;
    return syn::create_synscan_telescope_with_site(0, info, syn::SynScanVersion::V4, std::nullopt, std::nullopt,
                                                   std::nullopt, std::nullopt, syn::SynScanAlignmentSetting::Auto,
                                                   clock);
}

// Recipe of test_synscan_concurrency_stress.cpp: V4 and the default responder's 'K' echo, which the connect gates on.
Tier2Host tier2_host_synscan_telescope() {
    Tier2Host h = mount_server_host("synscan_telescope", "synscan", "synscan_telescope",
                                    alpacacore::test::FakeMountServer::default_responder(),
                                    on_default_clock<synscan_telescope_over>);
    h.park_unavailable =
        "FakeMountServer::default_responder() does not answer the SynScan position read (the driver logs 'Invalid "
        "SynScan RA/Dec response'), so park() throws DriverException before it can start the slew "
        "(fake_mount_server.h, synscan_telescope_driver.cpp park())";
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_ONSTEP
std::unique_ptr<AlpacaDriver> onstep_telescope_over(int port, bool hold, alpacacore::util::TaskClock& clock) {
    namespace ons = alpacacore::vendor::onstep;
    ons::ConnectionInfo info;
    info.type = ons::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = hold ? kHeldReplyTimeoutMs : 50;
    return ons::create_onstep_telescope(0, info, clock);
}

// The scripted OnStepX of the OnStep telescope tests, in the state `status` names (:GU#).
std::shared_ptr<alpacacore::test::ScriptedOnStep> sweep_onstepx(const char* status) {
    return std::make_shared<alpacacore::test::ScriptedOnStep>(alpacacore::test::OnStepScenario{.product = "OnStep",
                                                                                               .version = "10.23a",
                                                                                               .coordinate_mode = "1",
                                                                                               .status = status,
                                                                                               .local_time = "10:20:30",
                                                                                               .local_date = "10/28/26",
                                                                                               .utc_offset = "+00:00"});
}

// Not tracking, no GOTO, not parked. Once :hP# is accepted, :GU# reports parked, so a Park lands (#2468); the parked
// case steps the driver's status poll on a FakeTaskClock (connectable_on_clock).
Tier2Host tier2_host_onstep_telescope() {
    auto mount = sweep_onstepx("nNpEW180#");
    mount->set_on_command([m = mount.get()](const std::string& command) {
        if (command == ":hP#") m->set_status("nNPEW180#");
    });
    return mount_server_host_on_clock<onstep_telescope_over>("onstep_telescope", "onstep",
                                                             alpacacore::test::onstep_responder(mount));
}

// What a garbled OnStepX fake answers to every command: '#'-terminated, so the read ends at once, and no reply any
// focuser, rotator or feature read parses, so every poll fails. A silent fake costs each poll the wrapper's 1 s ack
// timeout (kSetAckTimeoutMs, no test seam) where a garbled one fails it at once (#3274); both leave the socket open,
// and the drivers' poll latch and link-loss rule count either failure the same (util::PolledState).
constexpr const char* kOnStepGarbledReply = "?#";

// An OnStepX with focuser 1 (OnStepX Focuser.command.cpp, af1d26bf; the controller of test_onstep_focuser.cpp, cut
// down): 0..50000 steps from a minimum of 100, at rest at 1100. `moving` makes :F1T# report a move that never ends
// once :F1s is accepted (tier 3). `silent` answers nothing (the snapshot rig's held frame); `garbled` answers
// kOnStepGarbledReply (the tier-3 fault and the snapshot rig's lost link).
struct OnStepFocuserFake {
    std::shared_ptr<std::atomic<bool>> silent = std::make_shared<std::atomic<bool>>(false);
    std::shared_ptr<std::atomic<bool>> garbled = std::make_shared<std::atomic<bool>>(false);
    std::shared_ptr<std::atomic<bool>> moving = std::make_shared<std::atomic<bool>>(false);
    std::shared_ptr<std::atomic<bool>> endless = std::make_shared<std::atomic<bool>>(false);
    std::shared_ptr<alpacacore::test::FakeMountServer> server;
};

alpacacore::test::FakeMountServer::Responder onstep_focuser_responder(const OnStepFocuserFake& fake, bool hold) {
    auto first = std::make_shared<std::atomic<bool>>(hold);
    // Framed: the blind stop and the status read after it can arrive in one chunk on a busy host.
    return alpacacore::test::FakeMountServer::hash_terminated([first, silent = fake.silent, garbled = fake.garbled,
                                                               moving = fake.moving,
                                                               endless = fake.endless](const std::string& c) {
        if (silent->load()) return std::string();
        if (garbled->load()) return std::string(kOnStepGarbledReply);
        if (first->exchange(false)) alpacacore::test::connect_hold(kHold);
        if (c.rfind(":GVP", 0) == 0) return std::string("On-Step#");
        if (c.rfind(":GVN", 0) == 0) return std::string("10.23a#");
        if (c == ":F1T#") {
            const bool now = moving->load();
            if (!endless->load()) moving->store(false);  // a move ends at the next status read
            return std::string(now ? "M3#" : "S3#");
        }
        if (c == ":F1g#") return std::string("1100#");
        if (c == ":F1i#") return std::string("100#");
        if (c == ":F1m#") return std::string("50100#");
        if (c == ":F1u#") return std::string("0.50000#");
        if (c == ":F1t#") return std::string("21.5#");
        if (c == ":F1c#" || c == ":F1c0#" || c == ":F1c1#") return std::string(c == ":F1c1#" ? "1" : "0");
        if (c.rfind(":F1s", 0) == 0) {
            moving->store(true);
            return std::string("1");
        }
        if (c == ":F1Q#") {
            moving->store(false);
            return std::string();
        }
        if (c.rfind(":GE", 0) == 0) return std::string("00#");
        return std::string("0");
    });
}

std::unique_ptr<AlpacaDriver> onstep_focuser_over(int port, bool hold, alpacacore::util::TaskClock& clock) {
    namespace ons = alpacacore::vendor::onstep;
    ons::ConnectionInfo info;
    info.type = ons::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = hold ? kHeldReplyTimeoutMs : 300;
    return ons::create_onstep_focuser(0, info, 1, clock);
}

Hosted onstep_focuser_hosted(bool hold, alpacacore::util::TaskClock& clock, std::shared_ptr<OnStepFocuserFake> fake) {
    fake->server = std::make_shared<alpacacore::test::FakeMountServer>(onstep_focuser_responder(*fake, hold));
    REQUIRE(fake->server->ok());
    Hosted hosted;
    hosted.driver = onstep_focuser_over(fake->server->port(), hold, clock);
    hosted.fake = fake;
    return hosted;
}

// The OnStepX focuser over FakeMountServer (test_onstep_focuser.cpp): the first reply held for kHold in the hold
// case, and a held, never-listening port for the failed connect.
Tier2Host tier2_host_onstep_focuser() {
    Tier2Host h{"onstep_focuser",
                "onstep",
                "focuser",
                "fake_mount_server.h",
                DeviceType::Focuser,
                "onstep_focuser",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        return onstep_focuser_hosted(hold, alpacacore::util::default_task_clock(),
                                     std::make_shared<OnStepFocuserFake>());
    };
    h.failing = []() {
        return host_over_held_port(SOCK_STREAM, [](int port) {
            return onstep_focuser_over(port, false, alpacacore::util::default_task_clock());
        });
    };
    return h;
}

// An OnStepX with a rotate-only rotator (OnStepX Rotator.command.cpp, af1d26bf; the controller of
// test_onstep_rotator.cpp, cut down): travel -180..180, at rest at 30 degrees. `moving` makes :rT# report a move that
// never ends once :rS is accepted (tier 3). `silent` answers nothing (the snapshot rig's held frame); `garbled`
// answers kOnStepGarbledReply (the tier-3 fault and the snapshot rig's lost link).
struct OnStepRotatorFake {
    std::shared_ptr<std::atomic<bool>> silent = std::make_shared<std::atomic<bool>>(false);
    std::shared_ptr<std::atomic<bool>> garbled = std::make_shared<std::atomic<bool>>(false);
    std::shared_ptr<std::atomic<bool>> moving = std::make_shared<std::atomic<bool>>(false);
    std::shared_ptr<std::atomic<bool>> endless = std::make_shared<std::atomic<bool>>(false);
    std::shared_ptr<alpacacore::test::FakeMountServer> server;
};

alpacacore::test::FakeMountServer::Responder onstep_rotator_responder(const OnStepRotatorFake& fake, bool hold) {
    auto first = std::make_shared<std::atomic<bool>>(hold);
    // Framed: the blind stop and the status read after it can arrive in one chunk on a busy host.
    return alpacacore::test::FakeMountServer::hash_terminated([first, silent = fake.silent, garbled = fake.garbled,
                                                               moving = fake.moving,
                                                               endless = fake.endless](const std::string& c) {
        if (silent->load()) return std::string();
        if (garbled->load()) return std::string(kOnStepGarbledReply);
        if (first->exchange(false)) alpacacore::test::connect_hold(kHold);
        if (c.rfind(":GVP", 0) == 0) return std::string("On-Step#");
        if (c.rfind(":GVN", 0) == 0) return std::string("10.23a#");
        if (c == ":GX98#") return std::string("R#");
        if (c == ":rT#") {
            const bool now = moving->load();
            if (!endless->load()) moving->store(false);  // a move ends at the next status read
            return std::string(now ? "M3#" : "S3#");
        }
        if (c == ":rG#") return std::string("+030*00#");
        if (c == ":rI#") return std::string("-180#");
        if (c == ":rM#") return std::string("180#");
        if (c == ":rD#") return std::string("0.00500#");
        if (c.rfind(":rS", 0) == 0) {
            moving->store(true);
            return std::string("1");
        }
        if (c == ":rQ#") {
            moving->store(false);
            return std::string();
        }
        if (c.rfind(":GE", 0) == 0) return std::string("00#");
        return std::string("0");
    });
}

std::unique_ptr<AlpacaDriver> onstep_rotator_over(int port, bool hold, alpacacore::util::TaskClock& clock) {
    namespace ons = alpacacore::vendor::onstep;
    ons::ConnectionInfo info;
    info.type = ons::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = hold ? kHeldReplyTimeoutMs : 300;
    return ons::create_onstep_rotator(0, info, clock);
}

Hosted onstep_rotator_hosted(bool hold, alpacacore::util::TaskClock& clock, std::shared_ptr<OnStepRotatorFake> fake) {
    fake->server = std::make_shared<alpacacore::test::FakeMountServer>(onstep_rotator_responder(*fake, hold));
    REQUIRE(fake->server->ok());
    Hosted hosted;
    hosted.driver = onstep_rotator_over(fake->server->port(), hold, clock);
    hosted.fake = fake;
    return hosted;
}

// The OnStepX rotator over FakeMountServer (test_onstep_rotator.cpp): the first reply held for kHold in the hold
// case, and a held, never-listening port for the failed connect.
Tier2Host tier2_host_onstep_rotator() {
    Tier2Host h{"onstep_rotator",
                "onstep",
                "rotator",
                "fake_mount_server.h",
                DeviceType::Rotator,
                "onstep_rotator",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        return onstep_rotator_hosted(hold, alpacacore::util::default_task_clock(),
                                     std::make_shared<OnStepRotatorFake>());
    };
    h.failing = []() {
        return host_over_held_port(SOCK_STREAM, [](int port) {
            return onstep_rotator_over(port, false, alpacacore::util::default_task_clock());
        });
    };
    return h;
}

// An OnStepX with two auxiliary features (OnStepX Features.command.cpp, af1d26bf; the controller of
// test_onstep_switch.cpp, cut down): slot 1 a switch, off, slot 2 an analog output at 128. `silent` answers nothing
// (the snapshot rig's held frame); `garbled` answers kOnStepGarbledReply (the snapshot rig's lost link).
struct OnStepSwitchFake {
    std::shared_ptr<std::atomic<bool>> silent = std::make_shared<std::atomic<bool>>(false);
    std::shared_ptr<std::atomic<bool>> garbled = std::make_shared<std::atomic<bool>>(false);
    std::shared_ptr<alpacacore::test::FakeMountServer> server;
};

alpacacore::test::FakeMountServer::Responder onstep_switch_responder(const OnStepSwitchFake& fake, bool hold) {
    auto first = std::make_shared<std::atomic<bool>>(hold);
    return [first, silent = fake.silent, garbled = fake.garbled](const std::string& c) {
        if (silent->load()) return std::string();
        if (garbled->load()) return std::string(kOnStepGarbledReply);
        if (first->exchange(false)) alpacacore::test::connect_hold(kHold);
        if (c.rfind(":GVP", 0) == 0) return std::string("On-Step#");
        if (c.rfind(":GVN", 0) == 0) return std::string("10.23a#");
        if (c == ":GXY0#") return std::string("11000000#");
        if (c == ":GXY1#") return std::string("Camera,1#");
        if (c == ":GXY2#") return std::string("Flat,2#");
        if (c == ":GXX1#") return std::string("0#");
        if (c == ":GXX2#") return std::string("128#");
        if (c.rfind(":SXX", 0) == 0) return std::string("1");
        if (c.rfind(":GE", 0) == 0) return std::string("00#");
        return std::string("0");
    };
}

std::unique_ptr<AlpacaDriver> onstep_switch_over(int port, bool hold, alpacacore::util::TaskClock& clock) {
    namespace ons = alpacacore::vendor::onstep;
    ons::ConnectionInfo info;
    info.type = ons::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = hold ? kHeldReplyTimeoutMs : 300;
    return ons::create_onstep_switch(0, info, clock);
}

Hosted onstep_switch_hosted(bool hold, alpacacore::util::TaskClock& clock, std::shared_ptr<OnStepSwitchFake> fake) {
    fake->server = std::make_shared<alpacacore::test::FakeMountServer>(onstep_switch_responder(*fake, hold));
    REQUIRE(fake->server->ok());
    Hosted hosted;
    hosted.driver = onstep_switch_over(fake->server->port(), hold, clock);
    hosted.fake = fake;
    return hosted;
}

// The OnStepX switch over FakeMountServer (test_onstep_switch.cpp): the first reply held for kHold in the hold case,
// and a held, never-listening port for the failed connect.
Tier2Host tier2_host_onstep_switch() {
    Tier2Host h{"onstep_switch",
                "onstep",
                "switch",
                "fake_mount_server.h",
                DeviceType::Switch,
                "onstep_switch",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        return onstep_switch_hosted(hold, alpacacore::util::default_task_clock(), std::make_shared<OnStepSwitchFake>());
    };
    h.failing = []() {
        return host_over_held_port(SOCK_STREAM, [](int port) {
            return onstep_switch_over(port, false, alpacacore::util::default_task_clock());
        });
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_SKYWATCHER
namespace sw = alpacacore::vendor::skywatcher;

// Recipe of test_skywatcher_concurrency_stress.cpp: the UDP mount fake. The parked case steps the driver's park
// waits on a FakeTaskClock (connectable_on_clock, #2584).
Tier2Host tier2_host_skywatcher_telescope() {
    auto make_on = [](int port, alpacacore::util::TaskClock& clock) -> std::unique_ptr<AlpacaDriver> {
        sw::ConnectionInfo info;
        info.type = sw::ConnectionType::Network;
        info.host = "127.0.0.1";
        info.udp_port = port;
        info.response_timeout_ms = 250;
        return sw::create_skywatcher_telescope(0, info, 39.7392, -104.9903, 1609.0, {}, {}, clock);
    };
    auto make = [make_on](int port) { return make_on(port, alpacacore::util::default_task_clock()); };
    Tier2Host h{"skywatcher_telescope",
                "skywatcher",
                "telescope",
                "fake_skywatcher_mount.h",
                DeviceType::Telescope,
                "skywatcher_telescope",
                {},
                true,
                {},
                ""};
    h.connectable = [make](bool hold) {
        auto mount = std::make_shared<alpacacore::test::FakeSkyWatcherMount>();
        if (hold) mount->hold_next_reply(kUdpMountHold);
        return host_over(mount, [&](const alpacacore::test::FakeSkyWatcherMount& m) { return make(m.port()); });
    };
    h.failing = [make]() { return host_over_held_port(SOCK_DGRAM, make); };
    h.connectable_on_clock = [make_on](alpacacore::util::TaskClock& clock) {
        return host_over(std::make_shared<alpacacore::test::FakeSkyWatcherMount>(),
                         [&](const alpacacore::test::FakeSkyWatcherMount& m) { return make_on(m.port(), clock); });
    };
    return h;
}

// Recipe of test_skywatcher_serial.cpp: the serial motor-board fake. The parked case steps the driver's park waits
// on a FakeTaskClock (connectable_on_clock, #2584).
Tier2Host tier2_host_skywatcher_telescope_serial() {
    auto make_on = [](const std::string& path, alpacacore::util::TaskClock& clock) -> std::unique_ptr<AlpacaDriver> {
        sw::ConnectionInfo info;
        info.type = sw::ConnectionType::Serial;
        info.port_path = path;
        info.baud_rate = 9600;
        info.response_timeout_ms = 300;
        return sw::create_skywatcher_telescope(0, info, -37.0, 175.0, 50.0, {}, {}, clock);
    };
    auto make = [make_on](const std::string& path) { return make_on(path, alpacacore::util::default_task_clock()); };
    Tier2Host h{"skywatcher_telescope_serial",
                "skywatcher",
                "telescope",
                "fake_skywatcher_serial_board.h",
                DeviceType::Telescope,
                "skywatcher_telescope",
                {},
                true,
                {},
                ""};
    // delay_next_reply(ms) with no command holds the reply to the next frame of any kind. protocol.connect()
    // only opens the port (skywatcher_protocol_wrapper.cpp connect_serial), so the next frame is the first
    // one the driver's set_connected sends, inside the connect task.
    h.connectable = [make](bool hold) {
        auto board = std::make_shared<alpacacore::test::FakeSkyWatcherSerialBoard>();
        if (hold) board->delay_next_reply(static_cast<int>(kSerialBoardHold.count()));
        return host_over(board,
                         [&](const alpacacore::test::FakeSkyWatcherSerialBoard& b) { return make(b.slave_path()); });
    };
    h.failing = [make]() {
        Hosted hosted;
        hosted.driver = make(kAbsentPort);
        return hosted;
    };
    h.connectable_on_clock = [make_on](alpacacore::util::TaskClock& clock) {
        return host_over(
            std::make_shared<alpacacore::test::FakeSkyWatcherSerialBoard>(),
            [&](const alpacacore::test::FakeSkyWatcherSerialBoard& b) { return make_on(b.slave_path(), clock); });
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_BISQUE
// The fake behind a Bisque row's Hosted: the scripted TheSkyX responder (fake_bisque_mount.h) and the loopback server
// that holds it, declared after it so the server stops first.
struct BisqueHosted {
    std::shared_ptr<alpacacore::test::FakeBisqueMount> mount = std::make_shared<alpacacore::test::FakeBisqueMount>();
    std::shared_ptr<alpacacore::test::FakeMountServer> server;
};

// The driver over a FakeBisqueMount on loopback TCP, on `clock`. With `hold` the handshake reply waits on the connect
// hold (connect_hold_gate.h), under the driver's 3 s reply timeout. A slew lands on its target, so the slew legs see
// an arrival.
Hosted bisque_telescope_hosted(bool hold, alpacacore::util::TaskClock& clock) {
    auto fake = std::make_shared<BisqueHosted>();
    fake->mount->land_on_target = true;
    auto first = std::make_shared<std::atomic<bool>>(hold);
    fake->server = std::make_shared<alpacacore::test::FakeMountServer>(
        [first, respond = fake->mount->responder()](const std::string& chunk) {
            if (first->exchange(false)) alpacacore::test::connect_hold(kHold);
            return respond(chunk);
        });
    REQUIRE(fake->server->ok());
    alpacacore::vendor::bisque::ConnectionInfo info;
    info.host = "127.0.0.1";
    info.tcp_port = fake->server->port();
    Hosted hosted;
    hosted.driver = alpacacore::vendor::bisque::create_bisque_telescope(0, info, clock);
    hosted.fake = fake;
    return hosted;
}

// Recipe of test_bisque_telescope.cpp: FakeBisqueMount's scripted default behind FakeMountServer. The first command
// is the handshake, so its held reply holds the connect; the park lands on the first IsParked poll, which would let
// the Park leg of case_t2_async_initiators pass although park() polls until the mount arrives (12 s in the fake
// ConformU run), so that leg is skipped until #2809.
Tier2Host tier2_host_bisque_telescope() {
    Tier2Host h{"bisque_telescope",
                "bisque",
                "telescope",
                "fake_bisque_mount.h",
                DeviceType::Telescope,
                "bisque_telescope",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) { return bisque_telescope_hosted(hold, alpacacore::util::default_task_clock()); };
    h.failing = [] {
        return host_over_held_port(SOCK_STREAM, [](int port) -> std::unique_ptr<AlpacaDriver> {
            alpacacore::vendor::bisque::ConnectionInfo info;
            info.host = "127.0.0.1";
            info.tcp_port = port;
            return alpacacore::vendor::bisque::create_bisque_telescope(0, info);
        });
    };
    h.connectable_on_clock = [](alpacacore::util::TaskClock& clock) { return bisque_telescope_hosted(false, clock); };
    h.park_waits_for_mount =
        "#2809: park() polls IsParked until the mount arrives (bisque_telescope_driver.cpp park()), so it does not "
        "return at once";
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
// The fake behind a Rainbow Astro row's Hosted: the stateful mount of fake_rainbowastro_mount.h and the
// FakeMountServer that serves it here, declared after it so the server (whose handler threads call the mount) stops
// first. The mount's '1' acks go out with its reply bytes (latency 0) and its MM/MME frames go in front of a reply, so
// every byte it writes comes back through this server's responder; the mount's own listener is never connected to.
struct RainbowAstroHosted {
    std::shared_ptr<alpacacore::test::FakeRainbowAstroMount> mount;
    std::shared_ptr<alpacacore::test::FakeMountServer> server;
};

// The driver over a FakeRainbowAstroMount whose motion is `motion`, on `clock`. With `hold` the first reply (the :AV#
// identity read) waits on the connect hold (connect_hold_gate.h), under a reply timeout raised past it.
Hosted rainbowastro_telescope_hosted(bool hold, alpacacore::util::TaskClock& clock,
                                     alpacacore::test::FakeMountMotionModel::Config motion) {
    namespace ra = alpacacore::vendor::rainbowastro;
    auto fake = std::make_shared<RainbowAstroHosted>();
    fake->mount = std::make_shared<alpacacore::test::FakeRainbowAstroMount>(std::move(motion));
    fake->mount->set_ack_latency(std::chrono::milliseconds(0));
    auto first = std::make_shared<std::atomic<bool>>(hold);
    fake->server =
        std::make_shared<alpacacore::test::FakeMountServer>([first, mount = fake->mount](const std::string& chunk) {
            if (first->exchange(false)) alpacacore::test::connect_hold(kHold);
            return mount->respond(chunk);
        });
    REQUIRE(fake->server->ok());
    ra::ConnectionInfo info;
    info.type = ra::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = fake->server->port();
    info.response_timeout_ms = hold ? kHeldReplyTimeoutMs : 250;
    Hosted hosted;
    hosted.driver = ra::create_rainbowastro_telescope(0, info, {}, clock);
    hosted.fake = fake;
    return hosted;
}

// Recipe of test_rainbowastro_concurrency_stress.cpp: the stateful mount on the real clock (the fake ConformU
// motion), which answers the identity, the poll set and the '1' acks, and runs a GOTO, a MoveAxis and the host-side
// park (an alt/az GOTO, then tracking off). The parked case steps the driver's park body and status poll, and the
// fake's motion with them, on a FakeTaskClock (connectable_on_clock).
Tier2Host tier2_host_rainbowastro_telescope() {
    Tier2Host h{"rainbowastro_telescope",
                "rainbowastro",
                "telescope",
                "fake_mount_server.h",
                DeviceType::Telescope,
                "rainbowastro_telescope",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        return rainbowastro_telescope_hosted(hold, alpacacore::util::default_task_clock(),
                                             alpacacore::test::FakeRainbowAstroMount::conformu_motion_config());
    };
    h.failing = [] {
        return host_over_held_port(SOCK_STREAM, [](int port) -> std::unique_ptr<AlpacaDriver> {
            namespace ra = alpacacore::vendor::rainbowastro;
            ra::ConnectionInfo info;
            info.type = ra::ConnectionType::Network;
            info.host = "127.0.0.1";
            info.tcp_port = port;
            info.response_timeout_ms = 250;
            return ra::create_rainbowastro_telescope(0, info);
        });
    };
    h.connectable_on_clock = [](alpacacore::util::TaskClock& clock) {
        return rainbowastro_telescope_hosted(false, clock, alpacacore::test::FakeRainbowAstroMount::motion_on(clock));
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_IOPTRON
// Recipe of test_ioptron_telescope.cpp (HAE16 EQ, 0012) and test_ioptron_ieaf_focuser.cpp.
Tier2Host tier2_host_ioptron_telescope() {
    namespace iop = alpacacore::vendor::ioptron;
    auto make = [](int port) -> std::unique_ptr<AlpacaDriver> {
        iop::ConnectionInfo info;
        info.type = iop::ConnectionType::Network;
        info.host = "127.0.0.1";
        info.tcp_port = port;
        return iop::create_ioptron_telescope(0, info);
    };
    Tier2Host h{"ioptron_telescope",
                "ioptron",
                "telescope",
                "fake_ioptron_mount.h",
                DeviceType::Telescope,
                "ioptron_telescope",
                {},
                true,
                {},
                ""};
    h.connectable = [make](bool hold) {
        auto mount = std::make_shared<alpacacore::test::FakeIoptronMount>("0012", 12.0);
        REQUIRE(mount->ok());
        mount->set_park_lands(true);  // :MP1# reads status 6, so the parked case reaches AtPark (#2562)
        if (hold) mount->hold_next_reply(kHold);
        return host_over(mount, [&](const alpacacore::test::FakeIoptronMount& m) { return make(m.port()); });
    };
    h.failing = [make]() { return host_over_held_port(SOCK_STREAM, make); };
    return h;
}

Tier2Host tier2_host_ioptron_focuser() {
    Tier2Host h{"ioptron_focuser",
                "ioptron",
                "focuser",
                "fake_ioptron_ieaf.h",
                DeviceType::Focuser,
                "ioptron_focuser",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto ieaf = std::make_shared<alpacacore::test::FakeIoptronIeaf>();
        if (hold) ieaf->hold_next_reply(kHold);
        return host_over(ieaf, [](const alpacacore::test::FakeIoptronIeaf& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::ioptron::create_ieaf_focuser(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::ioptron::create_ieaf_focuser(0, kAbsentPort);
        return hosted;
    };
    return h;
}
// The iEFW-15 on the iEAF fake: :DeviceInfo# answers model code 99 (5 slots), which the wheel driver needs; the fake's
// default model is the iEAF focuser, which it refuses (#2204).
Tier2Host tier2_host_ioptron_filterwheel() {
    Tier2Host h{"ioptron_filterwheel",
                "ioptron",
                "filterwheel",
                "fake_ioptron_ieaf.h",
                DeviceType::FilterWheel,
                "ioptron_filterwheel",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto iefw = std::make_shared<alpacacore::test::FakeIoptronIeaf>();
        iefw->set_model(99);
        if (hold) iefw->hold_next_reply(kHold);
        return host_over(iefw, [](const alpacacore::test::FakeIoptronIeaf& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::ioptron::create_iefw_filterwheel(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::ioptron::create_iefw_filterwheel(0, kAbsentPort);
        return hosted;
    };
    return h;
}
// The iFR focuser-rotator: both rows over FakeIoptronIfr, each device on its own fake (one session per fake).
Tier2Host tier2_host_ifr_focuser() {
    Tier2Host h{"ifr_focuser", "ifr", "focuser", "fake_ioptron_ifr.h", DeviceType::Focuser, "ifr_focuser", {},
                true,          {},    ""};
    h.connectable = [](bool hold) {
        auto fake = std::make_shared<alpacacore::test::FakeIoptronIfr>();
        if (hold) fake->hold_next_reply(kHold);  // the handshake read waits 2 s
        return host_over(fake, [](const alpacacore::test::FakeIoptronIfr& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::ioptron::create_ifr_focuser(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::ioptron::create_ifr_focuser(0, kAbsentPort);
        return hosted;
    };
    return h;
}
Tier2Host tier2_host_ifr_rotator() {
    Tier2Host h{"ifr_rotator", "ifr", "rotator", "fake_ioptron_ifr.h", DeviceType::Rotator, "ifr_rotator", {},
                true,          {},    ""};
    h.connectable = [](bool hold) {
        auto fake = std::make_shared<alpacacore::test::FakeIoptronIfr>();
        if (hold) fake->hold_next_reply(kHold);
        return host_over(fake, [](const alpacacore::test::FakeIoptronIfr& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::ioptron::create_ifr_rotator(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::ioptron::create_ifr_rotator(0, kAbsentPort);
        return hosted;
    };
    return h;
}
// FakeIGuiderV4L2 behind LockedIGuiderV4L2 (recipe of test_ioptron_iguider_camera.cpp), both in one holder: the
// driver keeps a reference to the seam.
struct IGuiderV4L2Hold {
    alpacacore::test::FakeIGuiderV4L2 fake;
    alpacacore::test::LockedIGuiderV4L2 v4l2{fake};
};

Tier2Host tier2_host_iguider_camera() {
    Tier2Host h{"iguider_camera",
                "iguider",
                "camera",
                "fake_iguider_v4l2.h",
                DeviceType::Camera,
                "iguider_camera",
                {},
                true,
                {},
                ""};
    const auto make = [](IGuiderV4L2Hold& s) -> std::unique_ptr<AlpacaDriver> {
        return alpacacore::vendor::ioptron::create_iguider_camera(0, "", s.v4l2);
    };
    h.connectable = [make](bool hold) {
        auto s = std::make_shared<IGuiderV4L2Hold>();
        if (hold) s->fake.open_delay = kHold;  // fake_iguider_v4l2.h: the explicit open() hook
        return host_over(s, make);
    };
    h.failing = [make]() {
        auto s = std::make_shared<IGuiderV4L2Hold>();
        s->fake.devices.clear();  // no iGuider attached: the connect fails at the scan
        return host_over(s, make);
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_SKYWATCHER
// The SynLink switch over its sysfs files. A connect is a handful of file reads and writes; the failing leg is a board
// whose SARADC is not the SynLink's.
Tier2Host tier2_host_skywatcher_switch() {
    Tier2Host h{"skywatcher_switch",
                "skywatcher",
                "switch",
                "fake_skywatcher_synlink_sysfs.h",
                DeviceType::Switch,
                "skywatcher_switch",
                {},
                false,
                {},
                ""};
    h.connecting_unobservable =
        "FakeSynlinkSysfs answers every file at once and has no delay knob (fake_skywatcher_synlink_sysfs.h read(), "
        "skywatcher_synlink_switch_driver.cpp SynlinkPorts::open())";
    const auto make = [](alpacacore::test::FakeSynlinkSysfs& sysfs) -> std::unique_ptr<AlpacaDriver> {
        return alpacacore::vendor::skywatcher::create_synlink_switch(
            0, alpacacore::vendor::skywatcher::SynlinkSwitchConfig{}, sysfs, alpacacore::util::default_task_clock());
    };
    h.connectable = [make](bool) { return host_over(std::make_shared<alpacacore::test::FakeSynlinkSysfs>(), make); };
    h.failing = [make]() {
        auto sysfs = std::make_shared<alpacacore::test::FakeSynlinkSysfs>();
        sysfs->set("/sys/bus/iio/devices/iio:device0/name", "not-a-synlink");
        return host_over(sysfs, make);
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_PEGASUSASTRO
Tier2Host tier2_host_pegasusastro_rotator() {
    Tier2Host h{"pegasusastro_rotator",
                "pegasusastro",
                "rotator",
                "fake_pegasusastro_falcon.h",
                DeviceType::Rotator,
                "pegasusastro_rotator",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto fake = std::make_shared<alpacacore::test::FakePegasusFalcon>();
        if (hold) fake->hold_next_reply(kHold);
        return host_over(fake, [](const alpacacore::test::FakePegasusFalcon& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::pegasusastro::create_pegasusastro_rotator(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::pegasusastro::create_pegasusastro_rotator(0, kAbsentPort);
        return hosted;
    };
    return h;
}
#endif
#ifdef ALPACACORE_ENABLE_ALNITAK
Tier2Host tier2_host_alnitak_covercalibrator() {
    Tier2Host h{"alnitak_covercalibrator",
                "alnitak",
                "covercalibrator",
                "fake_alnitak_flatpanel.h",
                DeviceType::CoverCalibrator,
                "alnitak_covercalibrator",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto fake = std::make_shared<alpacacore::test::FakeAlnitakFlatPanel>();
        if (hold) fake->hold_next_reply(kSerialBoardHold);  // the handshake asks again after 500 ms
        return host_over(fake, [](const alpacacore::test::FakeAlnitakFlatPanel& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::alnitak::create_alnitak_covercalibrator(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::alnitak::create_alnitak_covercalibrator(0, kAbsentPort);
        return hosted;
    };
    return h;
}
#endif
#ifdef ALPACACORE_ENABLE_DEEPSKYDAD
Tier2Host tier2_host_deepskydad_covercalibrator() {
    Tier2Host h{"deepskydad_covercalibrator",
                "deepskydad",
                "covercalibrator",
                "fake_deepskydad_flatpanel.h",
                DeviceType::CoverCalibrator,
                "deepskydad_covercalibrator",
                {},
                false,
                {},
                ""};
    h.connecting_unobservable =
        "FakeDeepSkyDadFlatPanel answers [GFRM] at once and has no reply-delay knob (fake_deepskydad_flatpanel.h "
        "handle(), deepskydad_flatpanel_protocol_wrapper.cpp Impl::connect())";
    h.connectable = [](bool) {
        auto panel = std::make_shared<alpacacore::test::FakeDeepSkyDadFlatPanel>();
        return host_over(
            panel, [](const alpacacore::test::FakeDeepSkyDadFlatPanel& f) -> std::unique_ptr<AlpacaDriver> {
                return alpacacore::vendor::deepskydad::create_deepskydad_covercalibrator(0, f.slave_path());
            });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::deepskydad::create_deepskydad_covercalibrator(0, kAbsentPort);
        return hosted;
    };
    return h;
}
#endif
#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
// The PrimaLuceLab focuser and ARCO: both rows over FakePrimaLuceLab, each device on its own fake (one session per
// fake), as the iFR rows.
Tier2Host tier2_host_primalucelab_focuser() {
    Tier2Host h{"primalucelab_focuser",
                "primalucelab",
                "focuser",
                "fake_primalucelab.h",
                DeviceType::Focuser,
                "primalucelab_focuser",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto fake = std::make_shared<alpacacore::test::FakePrimaLuceLab>();
        if (hold) fake->hold_next_reply(kHold);  // the MODNAME handshake read waits
        return host_over(fake, [](const alpacacore::test::FakePrimaLuceLab& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::primalucelab::create_primalucelab_focuser(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::primalucelab::create_primalucelab_focuser(0, kAbsentPort);
        return hosted;
    };
    return h;
}
Tier2Host tier2_host_primalucelab_rotator() {
    Tier2Host h{"primalucelab_rotator",
                "primalucelab",
                "rotator",
                "fake_primalucelab.h",
                DeviceType::Rotator,
                "primalucelab_rotator",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto fake = std::make_shared<alpacacore::test::FakePrimaLuceLab>();
        if (hold) fake->hold_next_reply(kHold);
        return host_over(fake, [](const alpacacore::test::FakePrimaLuceLab& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::primalucelab::create_primalucelab_rotator(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::primalucelab::create_primalucelab_rotator(0, kAbsentPort);
        return hosted;
    };
    return h;
}
// The ECCO2 over FakePrimaLuceLabEcco: the hold delays the handshake's first #GW! reply (under its 1 s timeout).
Tier2Host tier2_host_primalucelab_observingconditions() {
    Tier2Host h{"primalucelab_observingconditions",
                "primalucelab",
                "observingconditions",
                "fake_primalucelab_ecco.h",
                DeviceType::ObservingConditions,
                "primalucelab_observingconditions",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto fake = std::make_shared<alpacacore::test::FakePrimaLuceLabEcco>();
        if (hold) fake->hold_next_reply(kHold);
        return host_over(fake, [](const alpacacore::test::FakePrimaLuceLabEcco& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::primalucelab::create_primalucelab_ecco(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::primalucelab::create_primalucelab_ecco(0, kAbsentPort);
        return hosted;
    };
    return h;
}

// The ALTO cover motor: its own port and its own fake.
Tier2Host tier2_host_primalucelab_covercalibrator() {
    Tier2Host h{"primalucelab_covercalibrator",
                "primalucelab",
                "covercalibrator",
                "fake_primalucelab_alto.h",
                DeviceType::CoverCalibrator,
                "primalucelab_covercalibrator",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto fake = std::make_shared<alpacacore::test::FakePrimaLuceAlto>();
        if (hold) fake->hold_next_reply(kHold);  // the MODNAME handshake read waits
        return host_over(fake, [](const alpacacore::test::FakePrimaLuceAlto& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::primalucelab::create_primalucelab_alto(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::primalucelab::create_primalucelab_alto(0, kAbsentPort);
        return hosted;
    };
    return h;
}

// The GIOTTO flat panel: its own port and its own fake, behind the ALTO's catalog pair.
Tier2Host tier2_host_primalucelab_covercalibrator_giotto() {
    Tier2Host h{"primalucelab_covercalibrator_giotto",
                "primalucelab",
                "covercalibrator",
                "fake_primalucelab_giotto.h",
                DeviceType::CoverCalibrator,
                "primalucelab_covercalibrator_giotto",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto fake = std::make_shared<alpacacore::test::FakePrimaLuceGiotto>();
        if (hold) fake->hold_next_reply(kHold);  // the MODNAME handshake read waits
        return host_over(fake, [](const alpacacore::test::FakePrimaLuceGiotto& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::primalucelab::create_primalucelab_giotto(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::primalucelab::create_primalucelab_giotto(0, kAbsentPort);
        return hosted;
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_ASTROASIS
// FakeHidTransport behind the Locked decorator, over the by-path factory's driver. The fake answers every
// exchange at once, so the handshake cannot be held open.
Tier2Host tier2_host_astroasis_focuser() {
    Tier2Host h{"astroasis_focuser",
                "astroasis",
                "focuser",
                "fake_astroasis_hid.h",
                DeviceType::Focuser,
                "astroasis_focuser",
                {},
                false,
                {},
                ""};
    h.connecting_unobservable =
        "FakeHidTransport answers the handshake in-process with no delay knob (fake_astroasis_hid.h write(), "
        "astroasis_protocol_wrapper.cpp connect())";
    auto make = [](bool dead) {
        auto state = std::make_shared<alpacacore::test::FakeHidState>();
        state->dead = dead;
        Hosted hosted;
        hosted.driver = alpacacore::vendor::astroasis::create_astroasis_focuser(
            0, "/dev/hidraw-fake",
            std::make_unique<alpacacore::test::LockedAstroasisHidTransport>(
                std::make_unique<alpacacore::test::FakeHidTransport>(state)));
        hosted.fake = state;
        return hosted;
    };
    h.connectable = [make](bool) { return make(false); };
    // Reads time out, as a pulled cable does: the handshake gets no reply and connect fails.
    h.failing = [make]() { return make(true); };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
// The scripted upstream behind FakeHttpClient (no socket), shared by the tier-2 hosts and the snapshot rigs.
struct RemoteUpstreamFake {
    alpacacore::test::FakeHttpClient http;
    alpacacore::test::AlpacaUpstreamScript script;
    explicit RemoteUpstreamFake(alpacacore::test::AlpacaUpstreamScript::Kind kind =
                                    alpacacore::test::AlpacaUpstreamScript::Kind::ObservingConditions)
        : script(kind) {
        script.install(http);
    }
};

// The proxied ObservingConditions over the scripted upstream. The hold is FakeHttpClient's per-call delay, a
// connect_hold() site: while a ConnectHoldGate is alive the first call waits for its release (connect_hold_gate.h). The
// failing leg is an upstream that refuses every connection, as a stopped server does.
Tier2Host tier2_host_remotealpaca_observingconditions() {
    Tier2Host h{"remotealpaca_observingconditions",
                "remotealpaca",
                "observingconditions",
                "fake_http_client.h",
                DeviceType::ObservingConditions,
                "remotealpaca_observingconditions",
                {},
                true,
                {},
                ""};
    auto make = [](bool hold, bool refuse) {
        auto upstream = std::make_shared<RemoteUpstreamFake>();
        if (hold) upstream->http.set_delay(std::chrono::milliseconds(5));
        if (refuse) upstream->http.refuse_next(1000000);
        alpacacore::vendor::remotealpaca::RemoteObservingConditionsConfig config;
        config.host = "127.0.0.1";
        config.port = 11111;
        Hosted hosted;
        hosted.driver = alpacacore::vendor::remotealpaca::create_remotealpaca_observingconditions(
            0, config, upstream->http.client(), {}, alpacacore::util::default_task_clock());
        hosted.fake = upstream;
        return hosted;
    };
    h.connectable = [make](bool hold) { return make(hold, false); };
    h.failing = [make]() { return make(false, true); };
    return h;
}

// The proxied SafetyMonitor over the scripted upstream, as the observing conditions host. Its Connect makes seven
// calls, not some sixty, so the per-call hold is 50 ms: the handshake stays open past kHoldWindow.
Tier2Host tier2_host_remotealpaca_safetymonitor() {
    Tier2Host h{"remotealpaca_safetymonitor",
                "remotealpaca",
                "safetymonitor",
                "fake_http_client.h",
                DeviceType::SafetyMonitor,
                "remotealpaca_safetymonitor",
                {},
                true,
                {},
                ""};
    auto make = [](bool hold, bool refuse) {
        auto upstream =
            std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::SafetyMonitor);
        if (hold) upstream->http.set_delay(std::chrono::milliseconds(50));
        if (refuse) upstream->http.refuse_next(1000000);
        alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
        config.host = "127.0.0.1";
        config.port = 11111;
        Hosted hosted;
        hosted.driver = alpacacore::vendor::remotealpaca::create_remotealpaca_safetymonitor(
            0, config, upstream->http.client(), {}, alpacacore::util::default_task_clock());
        hosted.fake = upstream;
        return hosted;
    };
    h.connectable = [make](bool hold) { return make(hold, false); };
    h.failing = [make]() { return make(false, true); };
    return h;
}

// The proxied Rotator over the scripted upstream, as the safety monitor host: its Connect makes some fifteen calls, so
// a 50 ms per-call hold keeps the handshake open past kHoldWindow.
Tier2Host tier2_host_remotealpaca_rotator() {
    Tier2Host h{"remotealpaca_rotator",
                "remotealpaca",
                "rotator",
                "fake_http_client.h",
                DeviceType::Rotator,
                "remotealpaca_rotator",
                {},
                true,
                {},
                ""};
    auto make = [](bool hold, bool refuse) {
        auto upstream = std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::Rotator);
        if (hold) upstream->http.set_delay(std::chrono::milliseconds(50));
        if (refuse) upstream->http.refuse_next(1000000);
        alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
        config.host = "127.0.0.1";
        config.port = 11111;
        Hosted hosted;
        hosted.driver = alpacacore::vendor::remotealpaca::create_remotealpaca_rotator(
            0, config, upstream->http.client(), {}, alpacacore::util::default_task_clock());
        hosted.fake = upstream;
        return hosted;
    };
    h.connectable = [make](bool hold) { return make(hold, false); };
    h.failing = [make]() { return make(false, true); };
    return h;
}

// The proxied FilterWheel over the scripted upstream, as the safety monitor host: its Connect makes some nine calls,
// so a 50 ms per-call hold keeps the handshake open past kHoldWindow.
Tier2Host tier2_host_remotealpaca_filterwheel() {
    Tier2Host h{"remotealpaca_filterwheel",
                "remotealpaca",
                "filterwheel",
                "fake_http_client.h",
                DeviceType::FilterWheel,
                "remotealpaca_filterwheel",
                {},
                true,
                {},
                ""};
    auto make = [](bool hold, bool refuse) {
        auto upstream = std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::FilterWheel);
        if (hold) upstream->http.set_delay(std::chrono::milliseconds(50));
        if (refuse) upstream->http.refuse_next(1000000);
        alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
        config.host = "127.0.0.1";
        config.port = 11111;
        Hosted hosted;
        hosted.driver = alpacacore::vendor::remotealpaca::create_remotealpaca_filterwheel(
            0, config, upstream->http.client(), {}, alpacacore::util::default_task_clock());
        hosted.fake = upstream;
        return hosted;
    };
    h.connectable = [make](bool hold) { return make(hold, false); };
    h.failing = [make]() { return make(false, true); };
    return h;
}

// The proxied Switch over the scripted upstream, as the safety monitor host: its Connect makes some thirty calls (seven
// per switch of three), so a 20 ms per-call hold keeps the handshake open past kHoldWindow.
Tier2Host tier2_host_remotealpaca_switch() {
    Tier2Host h{"remotealpaca_switch",
                "remotealpaca",
                "switch",
                "fake_http_client.h",
                DeviceType::Switch,
                "remotealpaca_switch",
                {},
                true,
                {},
                ""};
    auto make = [](bool hold, bool refuse) {
        auto upstream = std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::Switch);
        if (hold) upstream->http.set_delay(std::chrono::milliseconds(20));
        if (refuse) upstream->http.refuse_next(1000000);
        alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
        config.host = "127.0.0.1";
        config.port = 11111;
        Hosted hosted;
        hosted.driver = alpacacore::vendor::remotealpaca::create_remotealpaca_switch(
            0, config, upstream->http.client(), {}, alpacacore::util::default_task_clock());
        hosted.fake = upstream;
        return hosted;
    };
    h.connectable = [make](bool hold) { return make(hold, false); };
    h.failing = [make]() { return make(false, true); };
    return h;
}

// The proxied Telescope over the scripted upstream: its Connect makes some fifty calls, so a 10 ms per-call hold keeps
// the handshake open past kHoldWindow. The scripted mount parks at once, and its unset targets answer
// InvalidOperation (the current Master Interfaces text), which the driver passes through unchanged. A 1 s poll, so the
// parked case's real-time wait for AtPark is one poll.
Tier2Host tier2_host_remotealpaca_telescope() {
    Tier2Host h{"remotealpaca_telescope",
                "remotealpaca",
                "telescope",
                "fake_http_client.h",
                DeviceType::Telescope,
                "remotealpaca_telescope",
                {},
                true,
                {},
                ""};
    auto make = [](bool hold, bool refuse) {
        auto upstream = std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::Telescope);
        if (hold) upstream->http.set_delay(std::chrono::milliseconds(10));
        if (refuse) upstream->http.refuse_next(1000000);
        alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
        config.host = "127.0.0.1";
        config.port = 11111;
        config.poll_period = std::chrono::seconds(1);
        Hosted hosted;
        hosted.driver = alpacacore::vendor::remotealpaca::create_remotealpaca_telescope(
            0, config, upstream->http.client(), {}, alpacacore::util::default_task_clock());
        hosted.fake = upstream;
        return hosted;
    };
    h.connectable = [make](bool hold) { return make(hold, false); };
    h.failing = [make]() { return make(false, true); };
    return h;
}

// The proxied Focuser over the scripted upstream, as the safety monitor host: its Connect makes some sixteen calls, so
// a 50 ms per-call hold keeps the handshake open past kHoldWindow.
Tier2Host tier2_host_remotealpaca_focuser() {
    Tier2Host h{"remotealpaca_focuser",
                "remotealpaca",
                "focuser",
                "fake_http_client.h",
                DeviceType::Focuser,
                "remotealpaca_focuser",
                {},
                true,
                {},
                ""};
    auto make = [](bool hold, bool refuse) {
        auto upstream = std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::Focuser);
        if (hold) upstream->http.set_delay(std::chrono::milliseconds(50));
        if (refuse) upstream->http.refuse_next(1000000);
        alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
        config.host = "127.0.0.1";
        config.port = 11111;
        Hosted hosted;
        hosted.driver = alpacacore::vendor::remotealpaca::create_remotealpaca_focuser(
            0, config, upstream->http.client(), {}, alpacacore::util::default_task_clock());
        hosted.fake = upstream;
        return hosted;
    };
    h.connectable = [make](bool hold) { return make(hold, false); };
    h.failing = [make]() { return make(false, true); };
    return h;
}

// The proxied Camera over the scripted upstream, as the rotator host: its Connect makes some sixty calls, so a 20 ms
// per-call hold keeps the handshake open past kHoldWindow.
Tier2Host tier2_host_remotealpaca_camera() {
    Tier2Host h{"remotealpaca_camera",
                "remotealpaca",
                "camera",
                "fake_http_client.h",
                DeviceType::Camera,
                "remotealpaca_camera",
                {},
                true,
                {},
                ""};
    auto make = [](bool hold, bool refuse) {
        auto upstream = std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::Camera);
        if (hold) upstream->http.set_delay(std::chrono::milliseconds(20));
        if (refuse) upstream->http.refuse_next(1000000);
        alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
        config.host = "127.0.0.1";
        config.port = 11111;
        Hosted hosted;
        hosted.driver = alpacacore::vendor::remotealpaca::create_remotealpaca_camera(
            0, config, upstream->http.client(), {}, alpacacore::util::default_task_clock());
        hosted.fake = upstream;
        return hosted;
    };
    h.connectable = [make](bool hold) { return make(hold, false); };
    h.failing = [make]() { return make(false, true); };
    h.expose = [](Hosted& hosted, double seconds) {
        dynamic_cast<alpacacore::CameraDriver&>(*hosted.driver).start_exposure(seconds, true);
        static_cast<RemoteUpstreamFake*>(hosted.fake.get())->script.finish_exposure();
    };
    return h;
}

// The proxied Dome over the scripted upstream, as the rotator host: its Connect makes some twenty calls, so a 50 ms
// per-call hold keeps the handshake open past kHoldWindow.
Tier2Host tier2_host_remotealpaca_dome() {
    Tier2Host h{"remotealpaca_dome",
                "remotealpaca",
                "dome",
                "fake_http_client.h",
                DeviceType::Dome,
                "remotealpaca_dome",
                {},
                true,
                {},
                ""};
    auto make = [](bool hold, bool refuse) {
        auto upstream = std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::Dome);
        if (hold) upstream->http.set_delay(std::chrono::milliseconds(50));
        if (refuse) upstream->http.refuse_next(1000000);
        alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
        config.host = "127.0.0.1";
        config.port = 11111;
        Hosted hosted;
        hosted.driver = alpacacore::vendor::remotealpaca::create_remotealpaca_dome(
            0, config, upstream->http.client(), {}, alpacacore::util::default_task_clock());
        hosted.fake = upstream;
        return hosted;
    };
    h.connectable = [make](bool hold) { return make(hold, false); };
    h.failing = [make]() { return make(false, true); };
    return h;
}

// The proxied CoverCalibrator over the scripted upstream, as the rotator host: its Connect makes some fifteen calls,
// so a 50 ms per-call hold keeps the handshake open past kHoldWindow.
Tier2Host tier2_host_remotealpaca_covercalibrator() {
    Tier2Host h{"remotealpaca_covercalibrator",
                "remotealpaca",
                "covercalibrator",
                "fake_http_client.h",
                DeviceType::CoverCalibrator,
                "remotealpaca_covercalibrator",
                {},
                true,
                {},
                ""};
    auto make = [](bool hold, bool refuse) {
        auto upstream =
            std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::CoverCalibrator);
        if (hold) upstream->http.set_delay(std::chrono::milliseconds(50));
        if (refuse) upstream->http.refuse_next(1000000);
        alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
        config.host = "127.0.0.1";
        config.port = 11111;
        Hosted hosted;
        hosted.driver = alpacacore::vendor::remotealpaca::create_remotealpaca_covercalibrator(
            0, config, upstream->http.client(), {}, alpacacore::util::default_task_clock());
        hosted.fake = upstream;
        return hosted;
    };
    h.connectable = [make](bool hold) { return make(hold, false); };
    h.failing = [make]() { return make(false, true); };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_WEEWX
// The WeeWX feed over FakeHttpClient (recipe of test_weewx_observingconditions.cpp). Connect makes one fetch, so the
// hold is that fetch's delay, a connect_hold() site (connect_hold_gate.h): kHold keeps it open past kHoldWindow, and
// the 5 s fetch timeout is never reached because the fake does not apply it. The failing leg is a feed that refuses
// every connection, as a stopped web server does.
Tier2Host tier2_host_weewx_observingconditions() {
    Tier2Host h{"weewx_observingconditions",
                "weewx",
                "observingconditions",
                "fake_http_client.h",
                DeviceType::ObservingConditions,
                "weewx_observingconditions",
                {},
                true,
                {},
                ""};
    auto make = [](bool hold, bool refuse) {
        auto http = std::make_shared<alpacacore::test::FakeHttpClient>([] {
            const long long now = static_cast<long long>(std::time(nullptr));
            return R"({"lcd_datasheet":{"current":{"outTemp":{"value":50.0,"units":"\u00b0F"},"outHumidity":{"value":40.0},)"
                   R"("dateTime":{"value":)" +
                   std::to_string(now) + "}}}}";
        });
        if (hold) http->set_delay(kHold);
        if (refuse) http->refuse_next(1000000);
        alpacacore::vendor::weewx::WeeWxHttpConfig config;
        config.url = "http://127.0.0.1:11111/weewx.json";
        Hosted hosted;
        hosted.driver = alpacacore::vendor::weewx::create_weewx_observingconditions(0, config, http->client());
        hosted.fake = http;
        return hosted;
    };
    h.connectable = [make](bool hold) { return make(hold, false); };
    h.failing = [make]() { return make(false, true); };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_OPENMETEO
// The Open-Meteo reply over FakeHttpClient (recipe of test_openmeteo_observingconditions.cpp), as WeeWX: Connect
// makes one fetch, whose delay is the hold; the failing leg refuses every connection.
Tier2Host tier2_host_openmeteo_observingconditions() {
    Tier2Host h{"openmeteo_observingconditions",
                "openmeteo",
                "observingconditions",
                "fake_http_client.h",
                DeviceType::ObservingConditions,
                "openmeteo_observingconditions",
                {},
                true,
                {},
                ""};
    auto make = [](bool hold, bool refuse) {
        auto http = std::make_shared<alpacacore::test::FakeHttpClient>([] {
            const long long now = static_cast<long long>(std::time(nullptr));
            return R"({"current":{"interval":900,"temperature_2m":10.0,"time":)" + std::to_string(now) + "}}";
        });
        if (hold) http->set_delay(kHold);
        if (refuse) http->refuse_next(1000000);
        alpacacore::vendor::openmeteo::OpenMeteoConfig config;
        Hosted hosted;
        hosted.driver = alpacacore::vendor::openmeteo::create_openmeteo_observingconditions(0, config, http->client());
        hosted.fake = http;
        return hosted;
    };
    h.connectable = [make](bool hold) { return make(hold, false); };
    h.failing = [make]() { return make(false, true); };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_OPENWEATHER
// The OpenWeather reply over FakeHttpClient (recipe of test_openweather_observingconditions.cpp), as WeeWX: Connect
// makes one fetch, whose delay is the hold; the failing leg refuses every connection.
Tier2Host tier2_host_openweather_observingconditions() {
    Tier2Host h{"openweather_observingconditions",
                "openweather",
                "observingconditions",
                "fake_http_client.h",
                DeviceType::ObservingConditions,
                "openweather_observingconditions",
                {},
                true,
                {},
                ""};
    auto make = [](bool hold, bool refuse) {
        auto http = std::make_shared<alpacacore::test::FakeHttpClient>([] {
            const long long now = static_cast<long long>(std::time(nullptr));
            return R"({"main":{"temp":10.0,"humidity":50,"grnd_level":962},"dt":)" + std::to_string(now) + "}";
        });
        if (hold) http->set_delay(kHold);
        if (refuse) http->refuse_next(1000000);
        alpacacore::vendor::openweather::OpenWeatherConfig config;
        config.api_key = "0123456789abcdef0123456789abcdef";
        Hosted hosted;
        hosted.driver =
            alpacacore::vendor::openweather::create_openweather_observingconditions(0, config, http->client());
        hosted.fake = http;
        return hosted;
    };
    h.connectable = [make](bool hold) { return make(hold, false); };
    h.failing = [make]() { return make(false, true); };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_ALLSKY
// The camera's server over FakeHttpClient (recipe of test_allsky_observingconditions.cpp): Connect makes one HEAD,
// whose delay is the hold; the failing leg refuses every connection. Each GET serves a new frame (a starless sky,
// CloudCover 100). The driver runs on a FakeTaskClock at night: CloudCover has a value only from a frame 5 minutes
// older on, so after_connect steps the poll 5 minutes and the DeviceState cases read a real member.
struct AllskyTier2Fake {
    std::shared_ptr<alpacacore::test::FakeHttpClient> http = std::make_shared<alpacacore::test::FakeHttpClient>();
    alpacacore::test::FakeTaskClock clock;
    std::atomic<int> frames{0};
};

Tier2Host tier2_host_allsky_observingconditions() {
    Tier2Host h{"allsky_observingconditions",
                "allsky",
                "observingconditions",
                "fake_http_client.h",
                DeviceType::ObservingConditions,
                "allsky_observingconditions",
                {},
                true,
                {},
                ""};
    auto make = [](bool hold, bool refuse) {
        auto fake = std::make_shared<AllskyTier2Fake>();
        fake->http->set_responder([raw = fake.get()](const alpacacore::test::FakeHttpClient::Request& r) {
            alpacacore::util::HttpResponse reply{200, "", "image/jpeg"};
            if (r.method == "GET") reply.body = alpacacore::test::allsky_tiny_jpeg_numbered(raw->frames.fetch_add(1));
            return reply;
        });
        if (hold) fake->http->set_delay(kHold);
        if (refuse) fake->http->refuse_next(1000000);
        alpacacore::vendor::allsky::AllskyCameraConfig config;
        config.image_url = "http://allsky.invalid/image.jpg";
        const auto night = std::chrono::system_clock::time_point(std::chrono::seconds(1795557600));
        Hosted hosted;
        hosted.driver = alpacacore::vendor::allsky::create_allsky_observingconditions(
            0, config, fake->http->client(), fake->clock, [night] { return night; });
        hosted.fake = fake;
        return hosted;
    };
    h.connectable = [make](bool hold) { return make(hold, false); };
    h.failing = [make]() { return make(false, true); };
    h.after_connect = [](Hosted& hosted) {
        auto& fake = *std::static_pointer_cast<AllskyTier2Fake>(hosted.fake);
        auto& oc = dynamic_cast<alpacacore::ObservingConditionsDriver&>(*hosted.driver);
        REQUIRE(fake.clock.wait_for_waiters(1, std::chrono::seconds(10)));  // the first frame is in
        for (int minute = 0; minute < 5; ++minute) {
            fake.clock.advance(std::chrono::minutes(1));
            REQUIRE(fake.clock.wait_for_woken_settled(std::chrono::seconds(10)));
        }
        CHECK(oc.get_cloud_cover() == 100.0);
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_GEMINI
// FakeGeminiFocuser over a pty; its handshake delay is the hold knob that makes Connecting
// deterministic (recipe of test_gemini_focuser.cpp).
Tier2Host tier2_host_gemini_focuser() {
    Tier2Host h{"gemini_focuser",
                "gemini",
                "focuser",
                "fake_gemini_focuser.h",
                DeviceType::Focuser,
                "gemini_focuser",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto fake = std::make_shared<alpacacore::test::FakeGeminiFocuser>();
        if (hold) fake->set_handshake_delay(kHoldDelay);
        return host_over(fake, [](const alpacacore::test::FakeGeminiFocuser& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::gemini::create_gemini_focuser(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::gemini::create_gemini_focuser(0, kAbsentPort);
        return hosted;
    };
    return h;
}

// fake_gemini_flatpanel.h answers as the Pro firmware by default, so this row hosts the gemini_covercalibrator_pro
// registry entry; the Rev2 and Lite rows below host the other two over the same fake.
Tier2Host tier2_host_gemini_covercalibrator() {
    Tier2Host h{"gemini_covercalibrator",
                "gemini",
                "covercalibrator",
                "fake_gemini_flatpanel.h",
                DeviceType::CoverCalibrator,
                "gemini_covercalibrator_pro",
                {},
                true,
                {},
                ""};
    // The Pro connect sleeps 100 ms, sends ">H#" and reads the identity reply with a 2 s timeout
    // (gemini_flatpanel_protocol_wrapper.cpp Impl::connect), so holding that reply holds the connect.
    h.connectable = [](bool hold) {
        auto panel = std::make_shared<alpacacore::test::FakeGeminiFlatPanel>();
        if (hold) panel->set_reply_delay(">H#", kFlatPanelHold);
        return host_over(panel, [](const alpacacore::test::FakeGeminiFlatPanel& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::gemini::create_gemini_flatpanel_pro(0, f.slave_path(), 9600);
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::gemini::create_gemini_flatpanel_pro(0, kAbsentPort, 9600);
        return hosted;
    };
    return h;
}

// The Rev2 and Lite firmwares connect like the Pro (the same Impl::connect), so the ">H#" hold holds them too.
Tier2Host tier2_host_gemini_covercalibrator_v2() {
    Tier2Host h{"gemini_covercalibrator_v2",
                "gemini",
                "covercalibrator",
                "fake_gemini_flatpanel_rev2.h",
                DeviceType::CoverCalibrator,
                "gemini_covercalibrator_v2",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto panel = std::make_shared<alpacacore::test::FakeGeminiFlatPanelRev2>();
        if (hold) panel->set_reply_delay(">H#", kFlatPanelHold);
        return host_over(panel,
                         [](const alpacacore::test::FakeGeminiFlatPanelRev2& f) -> std::unique_ptr<AlpacaDriver> {
                             return alpacacore::vendor::gemini::create_gemini_flatpanel_v2(0, f.slave_path(), 9600);
                         });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::gemini::create_gemini_flatpanel_v2(0, kAbsentPort, 9600);
        return hosted;
    };
    return h;
}

Tier2Host tier2_host_gemini_covercalibrator_lite() {
    Tier2Host h{"gemini_covercalibrator_lite",
                "gemini",
                "covercalibrator",
                "fake_gemini_flatpanel_lite.h",
                DeviceType::CoverCalibrator,
                "gemini_covercalibrator",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto panel = std::make_shared<alpacacore::test::FakeGeminiFlatPanelLite>();
        if (hold) panel->set_reply_delay(">H#", kFlatPanelHold);
        return host_over(panel,
                         [](const alpacacore::test::FakeGeminiFlatPanelLite& f) -> std::unique_ptr<AlpacaDriver> {
                             return alpacacore::vendor::gemini::create_gemini_flatpanel(0, f.slave_path(), 9600);
                         });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::gemini::create_gemini_flatpanel(0, kAbsentPort, 9600);
        return hosted;
    };
    return h;
}

Tier2Host tier2_host_gemini_switch() {
    Tier2Host h{"gemini_switch",
                "gemini",
                "switch",
                "fake_gemini_pdh.h",
                DeviceType::Switch,
                "gemini_switch",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto pdh = std::make_shared<alpacacore::test::FakeGeminiPdh>();
        if (hold) pdh->hold_next_reply(kHold);
        return host_over(pdh, [](const alpacacore::test::FakeGeminiPdh& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::gemini::create_gemini_pdh_switch(0, f.slave_path(), 19200);
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::gemini::create_gemini_pdh_switch(0, kAbsentPort, 19200);
        return hosted;
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_QHY
// FakeQHYSDK behind LockedQHYSDK (recipe of test_qhy_camera.cpp). Both live in one holder: the driver keeps a
// reference to the SDK.
struct QhySdkHold {
    alpacacore::test::FakeQHYSDK fake = alpacacore::test::FakeQHYSDK::with_one_camera("fake-qhy-0");
    alpacacore::test::LockedQHYSDK sdk{fake};
};

Tier2Host tier2_host_qhy_camera() {
    Tier2Host h{"qhy_camera", "qhy", "camera", "fake_qhy_sdk.h", DeviceType::Camera, "qhy_camera", {}, true, {}, ""};
    // The driver's connect calls sdk_.open_camera(id) (qhy_camera_driver.cpp), which the fake reports through
    // hit("open_camera"): the sanctioned before_call hook blocks that one named call. Set before the driver
    // exists and matched on the name only, so no other call is ever held.
    h.connectable = [](bool hold) {
        auto sdk_hold = std::make_shared<QhySdkHold>();
        if (hold) {
            sdk_hold->fake.before_call = [](const std::string& name) {
                if (name == "open_camera") alpacacore::test::connect_hold(kQhyOpenHold);
            };
        }
        return host_over(sdk_hold, [](QhySdkHold& s) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", s.sdk);
        });
    };
    h.failing = []() {
        auto hold = std::make_shared<QhySdkHold>();
        hold->fake.sdk_resource_available = false;  // fake_qhy_sdk.h: the resource load fails
        return host_over(hold, [](QhySdkHold& s) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", s.sdk);
        });
    };
    return h;
}

// The registry entry qhy_filterwheel_cfw3 is the backend this fake models.
Tier2Host tier2_host_qhy_filterwheel() {
    auto settings = []() {
        alpacacore::vendor::qhy::Cfw3Settings s;  // a pty never resets the fake: keep the boot wait short
        s.boot_timeout_ms = 150;
        s.reply_timeout_ms = 300;
        s.move_timeout_ms = 3000;
        return s;
    };
    Tier2Host h{"qhy_filterwheel",
                "qhy",
                "filterwheel",
                "fake_qhy_cfw3.h",
                DeviceType::FilterWheel,
                "qhy_filterwheel_cfw3",
                {},
                true,
                {},
                ""};
    h.connectable = [settings](bool hold) {
        auto wheel = std::make_shared<alpacacore::test::FakeQhyCfw3>();
        if (hold) wheel->hold_next_reply(kCfw3Hold);
        return host_over(wheel, [&](const alpacacore::test::FakeQhyCfw3& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, f.slave_path(), settings());
        });
    };
    h.failing = [settings]() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, kAbsentPort, settings());
        return hosted;
    };
    return h;
}

// The integrated CFW on the camera's own handle (registry entry qhy_filterwheel), over the camera row's SDK fake. Its
// connect opens the shared handle with sdk_.open_camera(id) (qhy_filterwheel_driver.cpp), held as for the camera.
Tier2Host tier2_host_qhy_filterwheel_sdk() {
    Tier2Host h{"qhy_filterwheel_sdk",
                "qhy",
                "filterwheel",
                "fake_qhy_sdk.h",
                DeviceType::FilterWheel,
                "qhy_filterwheel",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto sdk_hold = std::make_shared<QhySdkHold>();
        if (hold) {
            sdk_hold->fake.before_call = [](const std::string& name) {
                if (name == "open_camera") alpacacore::test::connect_hold(kQhyOpenHold);
            };
        }
        return host_over(sdk_hold, [](QhySdkHold& s) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", s.sdk);
        });
    };
    h.failing = []() {
        auto hold = std::make_shared<QhySdkHold>();
        hold->fake.sdk_resource_available = false;  // fake_qhy_sdk.h: the resource load fails
        return host_over(hold, [](QhySdkHold& s) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", s.sdk);
        });
    };
    return h;
}

Tier2Host tier2_host_qhy_focuser() {
    Tier2Host h{"qhy_focuser", "qhy", "focuser", "fake_qhy_qfocuser.h", DeviceType::Focuser, "qhy_focuser", {},
                true,          {},    ""};
    h.connectable = [](bool hold) {
        auto focuser = std::make_shared<alpacacore::test::FakeQhyQFocuser>();
        if (hold) focuser->hold_next_reply(kHold);
        return host_over(focuser, [](const alpacacore::test::FakeQhyQFocuser& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::qhy::create_qhy_focuser(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::qhy::create_qhy_focuser(0, kAbsentPort);
        return hosted;
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_TOUPTEK
struct ToupTekSdkHold {
    alpacacore::test::FakeToupTekSDK fake;
    alpacacore::test::LockedToupTekSDK sdk{fake};
    ToupTekSdkHold() {
        fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
        fake.cameras.back().model_name = "FakeCam One";  // as on real cameras: the name and the model are one string
    }
};

// Recipe of test_touptek_concurrency_stress.cpp.
Tier2Host tier2_host_touptek_camera() {
    Tier2Host h{"touptek_camera",
                "touptek",
                "camera",
                "fake_touptek_sdk.h",
                DeviceType::Camera,
                "touptek_camera",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto sdk_hold = std::make_shared<ToupTekSdkHold>();
        if (hold) {
            sdk_hold->fake.before_call = [](const std::string& name) {
                if (name == "open_camera_by_id") alpacacore::test::connect_hold(kHold);
            };
        }
        return host_over(sdk_hold, [](ToupTekSdkHold& s) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::touptek::create_touptek_camera(0, 0, s.sdk);
        });
    };
    h.failing = []() {
        auto hold = std::make_shared<ToupTekSdkHold>();
        hold->fake.throw_from.insert("open_camera_by_id");  // fake_touptek_sdk.h fault injection
        return host_over(hold, [](ToupTekSdkHold& s) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::touptek::create_touptek_camera(0, 0, s.sdk);
        });
    };
    h.expose = [](Hosted& hosted, double seconds) {
        static_cast<ToupTekSdkHold*>(hosted.fake.get())->fake.deliver_frame = true;
        dynamic_cast<alpacacore::CameraDriver&>(*hosted.driver).start_exposure(seconds, true);
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_TOUPTEK
// The AAF and AFW of test_touptek_concurrency_stress.cpp, each alone on the fake.
struct ToupTekFocuserHold {
    alpacacore::test::FakeToupTekSDK fake;
    alpacacore::test::LockedToupTekSDK sdk{fake};
    ToupTekFocuserHold() {
        alpacacore::test::FakeToupTekSDK::ToupFocuserInfo focuser;
        focuser.id = "fake-aaf-0";
        focuser.name = "FakeAAF";
        focuser.model_name = "AAF";
        fake.focusers.push_back(focuser);
    }
};
struct ToupTekWheelHold {
    alpacacore::test::FakeToupTekSDK fake;
    alpacacore::test::LockedToupTekSDK sdk{fake};
    ToupTekWheelHold() {
        alpacacore::test::FakeToupTekSDK::ToupFilterWheelInfo wheel;
        wheel.id = "fake-afw-0";
        wheel.name = "FakeAFW";
        wheel.model_name = "AFW-M";
        fake.wheels.push_back(wheel);
    }
};

// A ToupTek host over `Hold`: before_call holds the named open, throw_from fails it.
template <class Hold, class Make>
Tier2Host touptek_sdk_host(const char* id, const char* device_type, DeviceType type, const char* registry_id,
                           const char* open_call, Make make) {
    Tier2Host h{id, "touptek", device_type, "fake_touptek_sdk.h", type, registry_id, {}, true, {}, ""};
    h.connectable = [open_call, make](bool hold) {
        auto sdk_hold = std::make_shared<Hold>();
        if (hold) {
            sdk_hold->fake.before_call = [open_call](const std::string& name) {
                if (name == open_call) alpacacore::test::connect_hold(kHold);
            };
        }
        return host_over(sdk_hold, make);
    };
    h.failing = [open_call, make]() {
        auto sdk_hold = std::make_shared<Hold>();
        sdk_hold->fake.throw_from.insert(open_call);  // fake_touptek_sdk.h fault injection
        return host_over(sdk_hold, make);
    };
    return h;
}

// The thermal switch on the camera of ToupTekSdkHold, bound by index 0.
Tier2Host tier2_host_touptek_switch_thermal() {
    return touptek_sdk_host<ToupTekSdkHold>(
        "touptek_switch_thermal", "switch", DeviceType::Switch, "touptek_switch_thermal", "open_camera_by_id",
        [](ToupTekSdkHold& s) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, s.sdk);
        });
}

Tier2Host tier2_host_touptek_filterwheel() {
    return touptek_sdk_host<ToupTekWheelHold>(
        "touptek_filterwheel", "filterwheel", DeviceType::FilterWheel, "touptek_filterwheel", "open_filter_wheel_by_id",
        [](ToupTekWheelHold& s) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::touptek::create_touptek_filterwheel_by_index(0, 0, s.sdk);
        });
}

Tier2Host tier2_host_touptek_focuser() {
    return touptek_sdk_host<ToupTekFocuserHold>(
        "touptek_focuser", "focuser", DeviceType::Focuser, "touptek_focuser", "open_focuser_by_id",
        [](ToupTekFocuserHold& s) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::touptek::create_touptek_focuser_by_index(0, 0, s.sdk);
        });
}
#endif

#ifdef ALPACACORE_ENABLE_ALTAIR
// Recipe of altair_concurrency_stress.cpp: the touptek_camera host through the
// Altair factory, over the same fake.
Tier2Host tier2_host_altair_camera() {
    Tier2Host h{"altair_camera",
                "altair",
                "camera",
                "fake_touptek_sdk.h",
                DeviceType::Camera,
                "altair_camera",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto sdk_hold = std::make_shared<ToupTekSdkHold>();
        if (hold) {
            sdk_hold->fake.before_call = [](const std::string& name) {
                if (name == "open_camera_by_id") alpacacore::test::connect_hold(kHold);
            };
        }
        return host_over(sdk_hold, [](ToupTekSdkHold& s) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::altair::create_altair_camera(0, 0, s.sdk);
        });
    };
    h.failing = []() {
        auto hold = std::make_shared<ToupTekSdkHold>();
        hold->fake.throw_from.insert("open_camera_by_id");  // fake_touptek_sdk.h fault injection
        return host_over(hold, [](ToupTekSdkHold& s) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::altair::create_altair_camera(0, 0, s.sdk);
        });
    };
    h.expose = [](Hosted& hosted, double seconds) {
        static_cast<ToupTekSdkHold*>(hosted.fake.get())->fake.deliver_frame = true;
        dynamic_cast<alpacacore::CameraDriver&>(*hosted.driver).start_exposure(seconds, true);
    };
    return h;
}
#endif

#if defined(ALPACACORE_ENABLE_IOPTRON) && defined(ALPACACORE_IOPTRON_POWERBOX)
// The iMate PowerBox GPIO side: open_delay holds the connect open, fail_open fails it. The bundle holds the
// virtual clock the backend is stamped by, which the driver also runs on.
Tier2Host tier2_host_ioptron_switch() {
    Tier2Host h{"ioptron_switch",
                "ioptron",
                "switch",
                "fake_ioptron_gpio.h",
                DeviceType::Switch,
                "ioptron_switch",
                {},
                true,
                {},
                ""};
    const auto make = [](alpacacore::test::FakeIoptronGpio& rig) -> std::unique_ptr<AlpacaDriver> {
        return rig.make(alpacacore::vendor::ioptron::default_imate_powerbox_config());
    };
    h.connectable = [make](bool hold_open) {
        auto rig = std::make_shared<alpacacore::test::FakeIoptronGpio>();
        if (hold_open) rig->gpio.open_delay = kHold;
        return host_over(rig, make);
    };
    h.failing = [make]() {
        auto rig = std::make_shared<alpacacore::test::FakeIoptronGpio>();
        rig->gpio.fail_open();
        return host_over(rig, make);
    };
    return h;
}
#endif

#if defined(ALPACACORE_ENABLE_TOUPTEK) && defined(ALPACACORE_TOUPTEK_STELLAVITA)
// The StellaVita power box: open_delay holds the connect open, fail_open fails it. The bundle holds the virtual
// clock the backend is stamped by, which the driver also runs on.
Tier2Host tier2_host_touptek_switch() {
    Tier2Host h{"touptek_switch",
                "touptek",
                "switch",
                "fake_touptek_powerbox_sdk.h",
                DeviceType::Switch,
                "touptek_switch",
                {},
                true,
                {},
                ""};
    const auto make = [](alpacacore::test::FakeTouptekPowerbox& rig) -> std::unique_ptr<AlpacaDriver> {
        return rig.make(alpacacore::vendor::touptek::default_stellavita_config());
    };
    h.connectable = [make](bool hold_open) {
        auto rig = std::make_shared<alpacacore::test::FakeTouptekPowerbox>();
        if (hold_open) rig->gpio.open_delay = kHold;
        return host_over(rig, make);
    };
    h.failing = [make]() {
        auto rig = std::make_shared<alpacacore::test::FakeTouptekPowerbox>();
        rig->gpio.fail_open();
        return host_over(rig, make);
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_PLAYERONE
// The Player One camera over FakePlayerOneSDK. The iOptron iCAM row (ioptron_camera) is the same driver behind the
// iOptron factory (register_playerone_camera_factories()), its fake listing the camera by the iCAM's SDK name.
Tier2Host playerone_camera_host(const char* id, const char* vendor, const char* camera_name) {
    Tier2Host h{id, vendor, "camera", "fake_playerone_sdk.h", DeviceType::Camera, id, {}, true, {}, ""};
    h.connectable = [camera_name](bool hold) {
        auto sdk = std::make_shared<alpacacore::test::FakePlayerOneSDK>();
        if (camera_name != nullptr) sdk->set_camera_name(camera_name);
        if (hold) sdk->set_open_delay(kHold);
        return host_over(sdk, [](alpacacore::test::FakePlayerOneSDK& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::playerone::create_playerone_camera(0, 0, fake);
        });
    };
    h.failing = []() {
        auto sdk = std::make_shared<alpacacore::test::FakePlayerOneSDK>();
        sdk->set_no_cameras(true);
        return host_over(sdk, [](alpacacore::test::FakePlayerOneSDK& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::playerone::create_playerone_camera(0, 0, fake);
        });
    };
    return h;
}
Tier2Host tier2_host_playerone_camera() { return playerone_camera_host("playerone_camera", "playerone", nullptr); }
Tier2Host tier2_host_ioptron_camera() { return playerone_camera_host("ioptron_camera", "ioptron", "iCAM178M"); }

Tier2Host tier2_host_playerone_filterwheel() {
    Tier2Host h{"playerone_filterwheel",
                "playerone",
                "filterwheel",
                "fake_playerone_pw_sdk.h",
                DeviceType::FilterWheel,
                "playerone_filterwheel",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto sdk = std::make_shared<alpacacore::test::FakePlayerOnePWSDK>();
        if (hold) sdk->set_open_delay(kHold);
        return host_over(sdk, [](alpacacore::test::FakePlayerOnePWSDK& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::playerone::create_playerone_filterwheel(0, 0, fake);
        });
    };
    h.failing = []() {
        auto sdk = std::make_shared<alpacacore::test::FakePlayerOnePWSDK>();
        sdk->set_no_wheels(true);
        return host_over(sdk, [](alpacacore::test::FakePlayerOnePWSDK& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::playerone::create_playerone_filterwheel(0, 0, fake);
        });
    };
    return h;
}

// The thermal switch over the camera SDK fake, whose default camera reports a dew heater and a fan.
Tier2Host tier2_host_playerone_switch() {
    Tier2Host h{"playerone_switch",
                "playerone",
                "switch",
                "fake_playerone_sdk.h",
                DeviceType::Switch,
                "playerone_switch",
                {},
                true,
                {},
                ""};
    const auto make = [](alpacacore::test::FakePlayerOneSDK& fake) -> std::unique_ptr<AlpacaDriver> {
        return alpacacore::vendor::playerone::create_playerone_switch(0, 0, "", fake);
    };
    h.connectable = [make](bool hold) {
        auto sdk = std::make_shared<alpacacore::test::FakePlayerOneSDK>();
        sdk->set_thermal_controls(true, true);
        if (hold) sdk->set_open_delay(kHold);
        return host_over(sdk, make);
    };
    h.failing = [make]() {
        auto sdk = std::make_shared<alpacacore::test::FakePlayerOneSDK>();
        sdk->set_no_cameras(true);
        return host_over(sdk, make);
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_SVBONY
Tier2Host tier2_host_svbony_camera() {
    Tier2Host h{"svbony_camera",
                "svbony",
                "camera",
                "fake_svbony_sdk.h",
                DeviceType::Camera,
                "svbony_camera",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto sdk = std::make_shared<alpacacore::test::FakeSVBSDK>();
        if (hold) sdk->set_open_delay(kHold);
        return host_over(sdk, [](alpacacore::test::FakeSVBSDK& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::svbony::create_svbony_camera(0, 0, fake);
        });
    };
    h.failing = []() {
        auto sdk = std::make_shared<alpacacore::test::FakeSVBSDK>();
        sdk->set_camera_present(false);
        return host_over(sdk, [](alpacacore::test::FakeSVBSDK& fake) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::svbony::create_svbony_camera(0, 0, fake);
        });
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_SVBONY_POWER
// The SV241 Pro over FakeSvbonySv241: the hold delays the handshake's first reply (under its 1 s timeout).
Tier2Host tier2_host_svbony_switch() {
    Tier2Host h{"svbony_switch",
                "svbony",
                "switch",
                "fake_svbony_sv241.h",
                DeviceType::Switch,
                "svbony_switch",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto fake = std::make_shared<alpacacore::test::FakeSvbonySv241>();
        if (hold) fake->hold_next_reply(kHold);
        return host_over(fake, [](const alpacacore::test::FakeSvbonySv241& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::svbony::create_svbony_sv241_switch(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::svbony::create_svbony_sv241_switch(0, kAbsentPort);
        return hosted;
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_SVBONY_FOCUSER
Tier2Host tier2_host_svbony_focuser() {
    Tier2Host h{"svbony_focuser",
                "svbony",
                "focuser",
                "fake_svbony_sv242.h",
                DeviceType::Focuser,
                "svbony_focuser",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto fake = std::make_shared<alpacacore::test::FakeSvbonySv242>();
        if (hold) fake->hold_next_reply(kHold);
        return host_over(fake, [](const alpacacore::test::FakeSvbonySv242& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::svbony::create_svbony_sv242_focuser(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::svbony::create_svbony_sv242_focuser(0, kAbsentPort);
        return hosted;
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_GPHOTO
struct GPhotoSdkHold {
    alpacacore::test::FakeGPhotoSDK fake;
    alpacacore::test::LockedGPhotoSDK sdk{fake};
    alpacacore::test::FakeRawDecoder decoder;
    explicit GPhotoSdkHold(bool with_camera = true) {
        alpacacore::test::reset_gphoto_sensor_cache();
        if (!with_camera) return;
        alpacacore::test::FakeGPhotoSDK::FakeCamera cam;
        cam.model = alpacacore::test::unique_test_model("Nikon DSC D5300 contract sweep");
        cam.port = "usb:001,099";
        cam.choices["iso"] = {"100", "200", "400"};
        cam.choice_value["iso"] = "200";
        cam.choices["shutterspeed2"] = {"1/200", "1", "bulb"};
        cam.choice_value["shutterspeed2"] = "1/200";
        cam.toggle_value["bulb"] = false;
        fake.cameras.push_back(cam);
    }
};

// Recipe of test_gphoto_concurrency_stress.cpp.
Tier2Host tier2_host_gphoto_camera() {
    Tier2Host h{"gphoto_camera",
                "gphoto",
                "camera",
                "fake_gphoto_sdk.h",
                DeviceType::Camera,
                "gphoto_camera",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto sdk_hold = std::make_shared<GPhotoSdkHold>();
        if (hold) {
            sdk_hold->fake.before_call = [](const std::string& name) {
                if (name == "open_camera") alpacacore::test::connect_hold(kHold);
            };
        }
        return host_over(sdk_hold, [](GPhotoSdkHold& s) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, s.sdk, s.decoder);
        });
    };
    h.failing = []() {
        // No camera at index 0, the case test_gphoto_fake_sdk.cpp pins ("connect with no camera at the index").
        return host_over(std::make_shared<GPhotoSdkHold>(false), [](GPhotoSdkHold& s) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, s.sdk, s.decoder);
        });
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_WANDERERASTRO
// Frames copied from test_wandererastro_concurrency_stress.cpp (they live in that file's anonymous namespace).
constexpr const char* kWandererCoverFrame = "WandererCoverV4ProA20240301A10.0A270.0A10.0A12.5A0A0A0\n";
constexpr const char* kWandererSfwFrame = "WSFW368A20260124A3ABCDEFGHIA0A0A0A0A0A0A0A0A1A\n";
constexpr const char* kWandererBoxFrame =
    "ZXWBProV3A20250410A-127.00A-127.00A-127.00A45.20A21.30A1.50A0.20A0.30A13.10A1A1A1A1A1A1A0A0A0A1A1A120A\n";

Tier2Host tier2_host_wandererastro_covercalibrator() {
    Tier2Host h{"wandererastro_covercalibrator",
                "wandererastro",
                "covercalibrator",
                "fake_serial_streamer.h",
                DeviceType::CoverCalibrator,
                "wandererastro_covercalibrator",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto streamer = std::make_shared<alpacacore::test::FakeSerialStreamer>(
            kWandererCoverFrame, std::chrono::milliseconds(50), hold ? kHold : std::chrono::milliseconds(0));
        return host_over(streamer, [](const alpacacore::test::FakeSerialStreamer& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, kAbsentPort);
        return hosted;
    };
    return h;
}

Tier2Host tier2_host_wandererastro_filterwheel() {
    Tier2Host h{"wandererastro_filterwheel",
                "wandererastro",
                "filterwheel",
                "fake_serial_streamer.h",
                DeviceType::FilterWheel,
                "wandererastro_filterwheel",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto streamer = std::make_shared<alpacacore::test::FakeSerialStreamer>(
            kWandererSfwFrame, std::chrono::milliseconds(50), hold ? kHold : std::chrono::milliseconds(0));
        return host_over(streamer, [](const alpacacore::test::FakeSerialStreamer& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, kAbsentPort);
        return hosted;
    };
    return h;
}

Tier2Host tier2_host_wandererastro_switch() {
    Tier2Host h{"wandererastro_switch",
                "wandererastro",
                "switch",
                "fake_serial_streamer.h",
                DeviceType::Switch,
                "wandererastro_switch",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto streamer = std::make_shared<alpacacore::test::FakeSerialStreamer>(
            kWandererBoxFrame, std::chrono::milliseconds(50), hold ? kHold : std::chrono::milliseconds(0));
        return host_over(streamer, [](const alpacacore::test::FakeSerialStreamer& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, kAbsentPort);
        return hosted;
    };
    return h;
}

// The rotator turns at the ConformU host's rate (conformu_rotator_factories.h), so a move stays in flight for its
// travel time (the tier-3 control window needs one that lasts).
constexpr double kWandererRotatorMsPerDegree = 240.0;

Tier2Host tier2_host_wandererastro_rotator() {
    Tier2Host h{"wandererastro_rotator",
                "wandererastro",
                "rotator",
                "fake_wandererastro_rotator.h",
                DeviceType::Rotator,
                "wandererastro_rotator",
                {},
                true,
                {},
                ""};
    h.connectable = [](bool hold) {
        auto fake = std::make_shared<alpacacore::test::FakeWandererRotator>(kWandererRotatorMsPerDegree);
        if (hold) fake->hold_next_reply(kHold);  // the handshake read waits serial_timeout_s (3 s)
        return host_over(fake, [](const alpacacore::test::FakeWandererRotator& f) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, f.slave_path());
        });
    };
    h.failing = []() {
        Hosted hosted;
        hosted.driver = alpacacore::vendor::wandererastro::create_wandererastro_rotator(0, kAbsentPort);
        return hosted;
    };
    return h;
}
#endif

#ifdef ALPACACORE_ENABLE_JACKERY
// The Jackery power station over FakeJackeryUnit (fake_jackery_ble.h), one fresh synthetic unit per driver at the
// unit's default status (battery 75 %). Its teardown checks the unit's ledger as the vendor's own rigs do: nothing but
// the status query was written, and every private bus opened was closed.
struct JackeryHostUnit {
    std::shared_ptr<alpacacore::test::FakeJackeryUnit> unit = std::make_shared<alpacacore::test::FakeJackeryUnit>();

    JackeryHostUnit() = default;
    JackeryHostUnit(const JackeryHostUnit&) = delete;
    JackeryHostUnit& operator=(const JackeryHostUnit&) = delete;
    ~JackeryHostUnit() {
        if (std::uncaught_exceptions() > 0) return;
        CHECK(unit->violations().empty());
        CHECK(unit->opens() == unit->closes());
        CHECK(unit->in_flight() == 0);
    }
};

// The driver of `type` over the unit. `bare` drops the LockedJackeryBle decorator, so no decorator mutex is held across
// a held connect (the vendor's own hold cases do the same).
std::unique_ptr<AlpacaDriver> jackery_driver_over(DeviceType type, const std::shared_ptr<JackeryHostUnit>& host,
                                                  bool bare, alpacacore::util::TaskClock& clock) {
    namespace jackery = alpacacore::vendor::jackery;
    const jackery::JackeryConfig config{std::string(alpacacore::test::FakeJackeryUnit::kSerial)};
    auto make_ble = bare ? alpacacore::test::bare_fake_jackery_ble_factory(host->unit)
                         : alpacacore::test::fake_jackery_ble_factory(host->unit);
    if (type == DeviceType::SafetyMonitor) {
        return jackery::create_jackery_safetymonitor(0, config, std::move(make_ble), clock);
    }
    return jackery::create_jackery_switch(0, config, std::move(make_ble), clock);
}

// The hold is the unit's hold_next_connect(), a connect_hold() site: kHold with no gate alive, until the case's
// release() under a ConnectHoldGate (connect_hold_gate.h). The failing leg is a unit no scan sees (off or out of
// range), which the link refuses with NotConnected.
Tier2Host tier2_host_jackery(const char* id, const char* device_type, DeviceType type) {
    Tier2Host h{id, "jackery", device_type, "fake_jackery_ble.h", type, id, {}, true, {}, ""};
    h.connectable = [type](bool hold) {
        auto host = std::make_shared<JackeryHostUnit>();
        if (hold) host->unit->hold_next_connect(kHold);
        Hosted hosted;
        hosted.fake = host;
        hosted.driver = jackery_driver_over(type, host, hold, alpacacore::util::default_task_clock());
        return hosted;
    };
    h.failing = [type]() {
        auto host = std::make_shared<JackeryHostUnit>();
        host->unit->absent();
        Hosted hosted;
        hosted.fake = host;
        hosted.driver = jackery_driver_over(type, host, false, alpacacore::util::default_task_clock());
        return hosted;
    };
    return h;
}

Tier2Host tier2_host_jackery_safetymonitor() {
    return tier2_host_jackery("jackery_safetymonitor", "safetymonitor", DeviceType::SafetyMonitor);
}
Tier2Host tier2_host_jackery_switch() { return tier2_host_jackery("jackery_switch", "switch", DeviceType::Switch); }
#endif

// One X(id, kind) per hosted roster row, under the vendor's guard. kind decides which cases the row is
// registered for, so no case is registered where it would assert nothing: TEL = telescope (target flags and
// InvalidValue apply), PRB = other type with static out-of-range probes (InvalidValue applies), NPR = a type
// with no such probe (invalid_probe_reason_for() in contract_sweep.h states why; the guard case pins it),
// CAM = a camera, which has static probes (#2259) and also gets the ImageArray and while-exposing cases.
// clang-format off
#ifdef ALPACACORE_ENABLE_ZWO
#define CS2_ZWO(X) X(zwo_telescope, TEL) X(zwo_camera, CAM) X(zwo_filterwheel, PRB) X(zwo_focuser, NPR) X(zwo_rotator, PRB) X(zwo_switch, PRB) X(zwo_switch_asiair, PRB) X(zwo_switch_asiair_plus, PRB)
#else
#define CS2_ZWO(X)
#endif
#ifdef ALPACACORE_ENABLE_CELESTRON
#define CS2_CELESTRON(X) X(celestron_telescope, TEL) X(celestron_cgx_telescope, TEL) X(celestron_cgx_tcp_telescope, TEL) X(celestron_focuser, NPR) X(celestron_switch, PRB)
#else
#define CS2_CELESTRON(X)
#endif
#ifdef ALPACACORE_ENABLE_SYNSCAN
#define CS2_SYNSCAN(X) X(synscan_telescope, TEL)
#else
#define CS2_SYNSCAN(X)
#endif
#ifdef ALPACACORE_ENABLE_BISQUE
#define CS2_BISQUE(X) X(bisque_telescope, TEL)
#else
#define CS2_BISQUE(X)
#endif
#ifdef ALPACACORE_ENABLE_ONSTEP
#define CS2_ONSTEP(X) X(onstep_telescope, TEL) X(onstep_focuser, NPR) X(onstep_rotator, PRB) X(onstep_switch, PRB)
#else
#define CS2_ONSTEP(X)
#endif
#ifdef ALPACACORE_ENABLE_SKYWATCHER
#define CS2_SKYWATCHER(X) X(skywatcher_telescope, TEL) X(skywatcher_telescope_serial, TEL) X(skywatcher_switch, PRB)
#else
#define CS2_SKYWATCHER(X)
#endif
#ifdef ALPACACORE_IOPTRON_POWERBOX
#define CS2_IOPTRON_POWERBOX(X) X(ioptron_switch, PRB)
#else
#define CS2_IOPTRON_POWERBOX(X)
#endif
#ifdef ALPACACORE_ENABLE_IOPTRON
#define CS2_IOPTRON(X) \
    X(ioptron_telescope, TEL) X(ioptron_focuser, NPR) X(ioptron_filterwheel, PRB) X(iguider_camera, CAM) \
    X(ifr_focuser, NPR) X(ifr_rotator, PRB) CS2_IOPTRON_POWERBOX(X)
#else
#define CS2_IOPTRON(X)
#endif
#ifdef ALPACACORE_ENABLE_GEMINI
#define CS2_GEMINI(X) X(gemini_focuser, NPR) X(gemini_covercalibrator, PRB) X(gemini_covercalibrator_v2, PRB) X(gemini_covercalibrator_lite, PRB) X(gemini_switch, PRB)
#else
#define CS2_GEMINI(X)
#endif
#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
#define CS2_PRIMALUCELAB(X) X(primalucelab_focuser, NPR) X(primalucelab_rotator, PRB) X(primalucelab_observingconditions, PRB) X(primalucelab_covercalibrator, PRB) X(primalucelab_covercalibrator_giotto, PRB)
#else
#define CS2_PRIMALUCELAB(X)
#endif
#ifdef ALPACACORE_ENABLE_JACKERY
#define CS2_JACKERY(X) X(jackery_safetymonitor, NPR) X(jackery_switch, PRB)
#else
#define CS2_JACKERY(X)
#endif
#ifdef ALPACACORE_ENABLE_ASTROASIS
#define CS2_ASTROASIS(X) X(astroasis_focuser, NPR)
#else
#define CS2_ASTROASIS(X)
#endif
#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#define CS2_REMOTEALPACA(X) X(remotealpaca_observingconditions, PRB) X(remotealpaca_safetymonitor, NPR) X(remotealpaca_rotator, PRB) X(remotealpaca_filterwheel, PRB) X(remotealpaca_switch, PRB) X(remotealpaca_telescope, TEL) X(remotealpaca_focuser, NPR) X(remotealpaca_covercalibrator, PRB) X(remotealpaca_dome, PRB) X(remotealpaca_camera, CAM)
#else
#define CS2_REMOTEALPACA(X)
#endif
#ifdef ALPACACORE_ENABLE_WEEWX
#define CS2_WEEWX(X) X(weewx_observingconditions, PRB)
#else
#define CS2_WEEWX(X)
#endif
#ifdef ALPACACORE_ENABLE_OPENMETEO
#define CS2_OPENMETEO(X) X(openmeteo_observingconditions, PRB)
#else
#define CS2_OPENMETEO(X)
#endif
#ifdef ALPACACORE_ENABLE_OPENWEATHER
#define CS2_OPENWEATHER(X) X(openweather_observingconditions, PRB)
#else
#define CS2_OPENWEATHER(X)
#endif
#ifdef ALPACACORE_ENABLE_ALLSKY
#define CS2_ALLSKY(X) X(allsky_observingconditions, PRB)
#else
#define CS2_ALLSKY(X)
#endif
#ifdef ALPACACORE_ENABLE_PEGASUSASTRO
#define CS2_PEGASUSASTRO(X) X(pegasusastro_rotator, PRB)
#else
#define CS2_PEGASUSASTRO(X)
#endif
#ifdef ALPACACORE_ENABLE_ALNITAK
#define CS2_ALNITAK(X) X(alnitak_covercalibrator, PRB)
#else
#define CS2_ALNITAK(X)
#endif
#ifdef ALPACACORE_ENABLE_DEEPSKYDAD
#define CS2_DEEPSKYDAD(X) X(deepskydad_covercalibrator, PRB)
#else
#define CS2_DEEPSKYDAD(X)
#endif
#ifdef ALPACACORE_ENABLE_QHY
#define CS2_QHY(X) X(qhy_camera, CAM) X(qhy_filterwheel, PRB) X(qhy_filterwheel_sdk, PRB) X(qhy_focuser, NPR)
#else
#define CS2_QHY(X)
#endif
#ifdef ALPACACORE_TOUPTEK_STELLAVITA
#define CS2_TOUPTEK_STELLAVITA(X) X(touptek_switch, PRB)
#else
#define CS2_TOUPTEK_STELLAVITA(X)
#endif
#ifdef ALPACACORE_ENABLE_TOUPTEK
#define CS2_TOUPTEK(X) X(touptek_camera, CAM) X(touptek_switch_thermal, PRB) X(touptek_filterwheel, PRB) X(touptek_focuser, NPR) CS2_TOUPTEK_STELLAVITA(X)
#else
#define CS2_TOUPTEK(X)
#endif
#ifdef ALPACACORE_ENABLE_ALTAIR
#define CS2_ALTAIR(X) X(altair_camera, CAM)
#else
#define CS2_ALTAIR(X)
#endif
#ifdef ALPACACORE_ENABLE_SVBONY
#define CS2_SVBONY(X) X(svbony_camera, CAM)
#else
#define CS2_SVBONY(X)
#endif
#ifdef ALPACACORE_ENABLE_SVBONY_POWER
#define CS2_SVBONY_POWER(X) X(svbony_switch, PRB)
#else
#define CS2_SVBONY_POWER(X)
#endif
#ifdef ALPACACORE_ENABLE_SVBONY_FOCUSER
#define CS2_SVBONY_FOCUSER(X) X(svbony_focuser, NPR)
#else
#define CS2_SVBONY_FOCUSER(X)
#endif
#ifdef ALPACACORE_ENABLE_PLAYERONE
#define CS2_PLAYERONE(X) X(playerone_camera, CAM) X(playerone_filterwheel, PRB) X(playerone_switch, PRB) X(ioptron_camera, CAM)
#else
#define CS2_PLAYERONE(X)
#endif
#ifdef ALPACACORE_ENABLE_GPHOTO
#define CS2_GPHOTO(X) X(gphoto_camera, CAM)
#else
#define CS2_GPHOTO(X)
#endif
#ifdef ALPACACORE_ENABLE_WANDERERASTRO
#define CS2_WANDERERASTRO(X) X(wandererastro_covercalibrator, PRB) X(wandererastro_filterwheel, PRB) X(wandererastro_switch, PRB) X(wandererastro_rotator, PRB)
#else
#define CS2_WANDERERASTRO(X)
#endif
#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
#define CS2_RAINBOWASTRO(X) X(rainbowastro_telescope, TEL)
#else
#define CS2_RAINBOWASTRO(X)
#endif
#define CONTRACT_SWEEP_TIER2_HOSTS(X) \
    CS2_ZWO(X) \
    CS2_CELESTRON(X) \
    CS2_SYNSCAN(X) \
    CS2_BISQUE(X) \
    CS2_ONSTEP(X) \
    CS2_SKYWATCHER(X) \
    CS2_IOPTRON(X) \
    CS2_JACKERY(X) \
    CS2_ASTROASIS(X) \
    CS2_PRIMALUCELAB(X) \
    CS2_REMOTEALPACA(X) \
    CS2_WEEWX(X) \
    CS2_OPENMETEO(X) \
    CS2_OPENWEATHER(X) \
    CS2_ALLSKY(X) \
    CS2_ALNITAK(X) \
    CS2_DEEPSKYDAD(X) \
    CS2_PEGASUSASTRO(X) \
    CS2_GEMINI(X) \
    CS2_QHY(X) \
    CS2_TOUPTEK(X) \
    CS2_ALTAIR(X) \
    CS2_SVBONY(X) \
    CS2_SVBONY_POWER(X) \
    CS2_SVBONY_FOCUSER(X) \
    CS2_PLAYERONE(X) \
    CS2_GPHOTO(X) \
    CS2_WANDERERASTRO(X) \
    CS2_RAINBOWASTRO(X)
// clang-format on

// ---------------------------------------------------------------------------
// Tier 3 (issue #1861): failure after start. On a connected host the type's asynchronous operation starts (an
// exposure, a slew, a move), the fake then fails while it runs, and the completion property (ImageReady, Slewing,
// IsMoving, FilterWheel Position) must raise the failure: never a clean completion, and never "still running"
// past the budget (the ASCOM async FAQ, https://ascom-standards.org/AlpacaDeveloper/Async.htm; the shared rule
// "A failed async operation body keeps its error", ascom-contract.instructions.md). Before the fault the healthy
// fake keeps the operation running; after it the recipe undoes the fault and the property must still never report
// done. One recipe per tier-2 host of those five types, listed in CONTRACT_SWEEP_TIER3_HOSTS; the guard case pins
// the list to the tier-2 hosts.
// ---------------------------------------------------------------------------

struct Tier3Recipe {
    // The type's asynchronous initiator, on a healthy fake. It must return normally.
    std::function<void(Hosted&)> start;
    // Makes the fake fail while the operation runs.
    std::function<void(Hosted&)> fail;
    // Undoes `fail`: the fake answers again and still models the operation running (it never completes it).
    std::function<void(Hosted&)> recover;
    // What `fail` does to the fake, quoted in the failure message.
    const char* fault;
    // The driver over a fake that can run the operation, when the tier-2 host's fake cannot (its responder does not
    // model it); empty to use the tier-2 host's connectable. Same contract as Tier2Host::connectable.
    std::function<Hosted(bool hold)> connectable = {};
    // The real-time control and recover windows of the case; zero for kTier3Control and kTier3RecoverWindow. Only a
    // recipe from t3_on_clock whose driver has no real-time timer may shorten them (t3_on_clock_windows).
    std::chrono::milliseconds control_window{0};
    std::chrono::milliseconds recover_window{0};
};

bool is_tier3_type(DeviceType t) {
    return t == DeviceType::Camera || t == DeviceType::Telescope || t == DeviceType::Focuser ||
           t == DeviceType::Rotator || t == DeviceType::FilterWheel || t == DeviceType::Dome;
}

// One read of the completion property: `done` when it reports the operation finished; `code` the AlpacaException it
// raised, -1 when none. Any other exception passes through.
struct T3Read {
    bool done = false;
    int code = -1;
    std::string message;
};

T3Read t3_read(AlpacaDriver& d, DeviceType type) {
    T3Read r;
    try {
        switch (type) {
            case DeviceType::Camera:
                r.done = dynamic_cast<alpacacore::CameraDriver&>(d).get_image_ready();
                break;
            case DeviceType::Telescope:
                r.done = !dynamic_cast<alpacacore::TelescopeDriver&>(d).get_slewing();
                break;
            case DeviceType::Focuser:
                r.done = !dynamic_cast<alpacacore::FocuserDriver&>(d).get_is_moving();
                break;
            case DeviceType::Rotator:
                r.done = !dynamic_cast<alpacacore::RotatorDriver&>(d).get_is_moving();
                break;
            case DeviceType::Dome:
                r.done = !dynamic_cast<alpacacore::DomeDriver&>(d).get_slewing();
                break;
            case DeviceType::FilterWheel:
                // -1 is the moving sentinel (IFilterWheelV3 Position); any slot is a finished move.
                r.done = dynamic_cast<alpacacore::FilterWheelDriver&>(d).get_position() != -1;
                break;
            default:
                FAIL("no tier-3 completion property for this device type");
        }
    } catch (const AlpacaException& e) {
        r.code = e.error_code();
        r.message = e.what();
    }
    return r;
}

const char* t3_outcome(const T3Read& r) {
    return r.code != -1 ? "raised" : (r.done ? "reported done" : "still running");
}

// The longest real wait after the fault is the QHY CFW3 move wait (12 s from the start, 11 s after the fault): a
// protocol-wrapper wire deadline on steady_clock (decision 0005 rule 6), in a driver not on the task clock. A recipe
// whose raise waits on a driver timer on the task clock moves its fake clock past that timer instead (0005 rule 2).
// The rest is margin so a slow runner does not turn a late raise into "still running".
constexpr std::chrono::seconds kTier3Budget{20};
// How long the healthy fake must keep the operation running before the fault.
constexpr std::chrono::seconds kTier3Control{1};
// How long the case watches the property after recover. A recipe on the task clock has already stepped its polls
// in `recover` (t3_on_clock); a driver not on the clock gets three seconds of its real-time status poll to see the
// answering fake.
constexpr std::chrono::seconds kTier3RecoverWindow{3};

[[maybe_unused]] void case_t3_failure_after_start(const Tier2Host& h, const Tier3Recipe& r) {
    REQUIRE(is_tier3_type(h.type));
    INFO(h.id << " over " << h.fake_header << "; fault: " << r.fault);
    Hosted hosted = r.connectable ? r.connectable(false) : h.connectable(false);
    REQUIRE(hosted.driver != nullptr);
    REQUIRE(connect_and_observe(*hosted.driver).settled);
    REQUIRE(hosted.driver->get_connected());
    {
        int start_code = -1;
        std::string start_message;
        try {
            r.start(hosted);
        } catch (const AlpacaException& e) {
            start_code = e.error_code();
            start_message = e.what();
        }
        INFO("the initiator threw " << start_code << ": '" << start_message << "'");
        REQUIRE(start_code == -1);
    }
    // Control: on the healthy fake the operation keeps running, neither raising nor finishing, so the raise below is
    // the fault's. A fake that finished (or failed) the operation by itself would let a driver that ignores every
    // failure pass.
    const std::chrono::milliseconds control = r.control_window.count() > 0 ? r.control_window : kTier3Control;
    for (const auto until = Clock::now() + control; Clock::now() < until;) {
        const T3Read rd = t3_read(*hosted.driver, h.type);
        INFO("completion property before the fault: " << t3_outcome(rd) << " (code " << rd.code << ", '" << rd.message
                                                      << "')");
        REQUIRE(rd.code == -1);
        REQUIRE_FALSE(rd.done);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    r.fail(hosted);
    T3Read after;
    for (const auto deadline = Clock::now() + kTier3Budget; Clock::now() < deadline;) {
        after = t3_read(*hosted.driver, h.type);
        if (after.done || after.code != -1) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    INFO("completion property after the fault: " << t3_outcome(after) << " (code " << after.code << ", '"
                                                 << after.message << "')");
    CHECK_FALSE(after.done);
    REQUIRE(after.code != -1);
    // Every fault keeps the transport open, and the case ends well inside util::kLinkStalenessBound (30 s), so the
    // link is faulted, not lost: the read raises the operation's failure, not NotConnected (CONTEXT.md "Connected
    // vs link health", decision 0009).
    CHECK(after.code != err::NotConnected);
    // While the fault lasts the link stays faulted, so the next read raises too (decision 0009 rule 1).
    CHECK(t3_read(*hosted.driver, h.type).code != -1);
    // The fake answers again: the next good reply may clear the link fault (0009 rule 1), but the operation it
    // interrupted never finished, so the property raises a failure the body kept or reports the operation running;
    // done is a body that swallowed the failure behind the live link fault ("A failed async operation body keeps its
    // error", ascom-contract.instructions.md).
    r.recover(hosted);
    T3Read recovered;
    const std::chrono::milliseconds window = r.recover_window.count() > 0 ? r.recover_window : kTier3RecoverWindow;
    for (const auto until = Clock::now() + window; Clock::now() < until;) {
        recovered = t3_read(*hosted.driver, h.type);
        if (recovered.done) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    INFO("completion property after recover: " << t3_outcome(recovered) << " (code " << recovered.code << ", '"
                                               << recovered.message << "')");
    CHECK_FALSE(recovered.done);
}

// #2259: a camera with an exposure running. The exposure starts through the camera's tier-3 recipe on its healthy fake
// (the same start the failure-after-start case uses), so it keeps running while the probes run. A bad argument still
// answers InvalidValue (argument checks precede the exposing check, decided 2026-11-16) and a good value answers
// InvalidOperation. The recipe's fault then ends the exposure, so no held fake call outlives the case.
[[maybe_unused]] void case_t2_camera_while_exposing(const Tier2Host& h, const Tier3Recipe& r) {
    REQUIRE(h.type == DeviceType::Camera);
    INFO(h.id << " over " << h.fake_header);
    Hosted hosted = r.connectable ? r.connectable(false) : h.connectable(false);
    REQUIRE(hosted.driver != nullptr);
    REQUIRE(connect_and_observe(*hosted.driver).settled);
    REQUIRE(hosted.driver->get_connected());
    auto& c = dynamic_cast<alpacacore::CameraDriver&>(*hosted.driver);
    const CameraGoodValues good = camera_good_values(c);
    r.start(hosted);
    {
        INFO("the recipe's exposure must still be running when the probes start");
        REQUIRE_FALSE(c.get_image_ready());
        REQUIRE(c.get_camera_state() != alpacacore::CameraState::Idle);
    }
    for (const auto& p : invalid_value_probes(c, DeviceType::Camera)) check_invalid_value_probe(h.id, kExposing, p);
    for (const auto& p : camera_device_probes(c)) check_invalid_value_probe(h.id, kExposing, p);
    for (const auto& p : camera_exposing_refusal_probes(c, good)) check_exposing_refusal_probe(h.id, p);
    r.fail(hosted);
    r.recover(hosted);
}

// Initiators shared by the recipes; [[maybe_unused]] because a build with none of their vendors calls none.
[[maybe_unused]] void t3_start_slew(Hosted& hosted, double ra_offset_hours, double dec) {
    auto& t = dynamic_cast<alpacacore::TelescopeDriver&>(*hosted.driver);
    if (t.get_can_set_tracking() && !t.get_tracking()) t.set_tracking(true);
    t.slew_to_coordinates_async(std::fmod(t.get_right_ascension() + ra_offset_hours + 24.0, 24.0), dec);
}

// A slew to `ha_hours` west of the meridian, which no mount here takes as a meridian flip.
[[maybe_unused]] void t3_start_slew_at_hour_angle(Hosted& hosted, double ha_hours, double dec) {
    auto& t = dynamic_cast<alpacacore::TelescopeDriver&>(*hosted.driver);
    if (t.get_can_set_tracking() && !t.get_tracking()) t.set_tracking(true);
    t.slew_to_coordinates_async(std::fmod(t.get_sidereal_time() - ha_hours + 24.0, 24.0), dec);
}

[[maybe_unused]] void t3_start_focuser_move(Hosted& hosted, int steps_away) {
    auto& f = dynamic_cast<alpacacore::FocuserDriver&>(*hosted.driver);
    f.move(f.get_absolute() ? f.get_position() + steps_away : steps_away);
}

[[maybe_unused]] void t3_start_exposure(Hosted& hosted, double seconds) {
    dynamic_cast<alpacacore::CameraDriver&>(*hosted.driver).start_exposure(seconds, true);
}

template <class Fake>
Fake& t3_fake(Hosted& hosted) {
    return *static_cast<Fake*>(hosted.fake.get());
}

// A recipe whose raise or recover waits on a driver timer on the task clock (decision 0005 rule 2) builds the driver
// on one of these and steps it in its own legs, so its case's real-time loops wait on no driver timer, only on wire
// reads (0005 rule 6). The recipe's lambdas hold it, so it outlives the Hosted driver.
using T3Clock = std::shared_ptr<alpacacore::test::FakeTaskClock>;

// One poll tick of every driver stepped here (100 ms to 1 s periods); each step waits for the woken threads to
// settle, as advance_until() in test_celestron_async_slew_failure.cpp does.
constexpr std::chrono::milliseconds kT3Step{250};

// Steps `clock` until `done` holds, at most `virtual_limit` of virtual time; returns whether `done` held.
[[maybe_unused]] bool t3_step(alpacacore::test::FakeTaskClock& clock, std::chrono::milliseconds virtual_limit,
                              const std::function<bool()>& done = {}) {
    for (std::chrono::milliseconds stepped{0}; stepped < virtual_limit; stepped += kT3Step) {
        if (done && done()) return true;
        clock.wait_for_waiters(1, std::chrono::milliseconds(100));
        clock.advance(kT3Step);
        clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
    return done && done();
}

// `r` on `clock`: `start` steps 3 s so the control leg reads state the healthy polls refreshed; `fail` steps until
// the property raises or reports done, at most 15 s, so a 3-failure latch on a 1 s poll trips and the link stays
// inside util::kLinkStalenessBound (30 s); `recover` steps 3 s, three periods of the slowest poll (1 s:
// kStatusPollPeriod in the Celestron, SynScan and OnStep telescope drivers), so the driver sees the answering fake.
[[maybe_unused]] Tier3Recipe t3_on_clock(Tier3Recipe r, DeviceType type, T3Clock clock) {
    r.start = [start = std::move(r.start), clock](Hosted& hosted) {
        start(hosted);
        t3_step(*clock, std::chrono::seconds(3));
    };
    r.fail = [fail = std::move(r.fail), type, clock](Hosted& hosted) {
        fail(hosted);
        t3_step(*clock, std::chrono::seconds(15), [&] {
            const T3Read rd = t3_read(*hosted.driver, type);
            return rd.done || rd.code != -1;
        });
    };
    r.recover = [recover = std::move(r.recover), clock](Hosted& hosted) {
        recover(hosted);
        t3_step(*clock, std::chrono::seconds(3));
    };
    return r;
}

// The real-time windows of a recipe on the task clock whose driver waits on no real-time timer, only on wire reads
// (decision 0005 rules 1 and 6), applied to what t3_on_clock returned. Its `start` and `recover` have already stepped
// 3 s of polls, each step waiting for the woken polls to settle, and nothing moves the clock after them: the full
// windows of kTier3Control and kTier3RecoverWindow, kept for drivers whose status poll runs in real time, would read
// the same state for 4 s more (#3274). 250 ms still reads the property about 25 times in each.
constexpr std::chrono::milliseconds kTier3OnClockWindow{250};

[[maybe_unused]] Tier3Recipe t3_on_clock_windows(Tier3Recipe r) {
    r.control_window = kTier3OnClockWindow;
    r.recover_window = kTier3OnClockWindow;
    return r;
}

#if defined(ALPACACORE_ENABLE_ZWO) || defined(ALPACACORE_ENABLE_CELESTRON) || defined(ALPACACORE_ENABLE_SYNSCAN) || \
    defined(ALPACACORE_ENABLE_ONSTEP)
// FakeMountServer rows: the tier-2 responders answer a fixed reply and model no goto, so each row's recipe brings a
// responder whose goto, once started, never ends (the slew status keeps reporting it running). The goto starts, then
// the mount stops answering with the socket open.
// `started` is set by the responder when the GOTO reaches it, so the fault lands on a goto the mount is running, not on
// its dispatch. All four drivers are on the task clock: `make(port, hold, clock)` builds one on the recipe's clock.
template <class MakeDriver>
Tier3Recipe tier3_mount_server_recipe(const char* id, const char* vendor, std::shared_ptr<std::atomic<bool>> started,
                                      alpacacore::test::FakeMountServer::Responder r, MakeDriver make) {
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    auto on_clock = [make, clock](int port, bool hold) { return make(port, hold, *clock); };
    return t3_on_clock({[](Hosted& hosted) { t3_start_slew_at_hour_angle(hosted, 1.0, 30.0); },
                        [started](Hosted& hosted) {
                            const auto deadline = Clock::now() + std::chrono::seconds(5);
                            while (!started->load() && Clock::now() < deadline)
                                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                            REQUIRE(started->load());
                            t3_fake<MountServerHold>(hosted).silent->store(true);
                        },
                        [](Hosted& hosted) { t3_fake<MountServerHold>(hosted).silent->store(false); },
                        "FakeMountServer responder silent mid-goto",
                        mount_server_host(id, vendor, id, std::move(r), on_clock).connectable},
                       DeviceType::Telescope, clock);
}
#endif

#ifdef ALPACACORE_ENABLE_CELESTRON
// A NexStar hand controller on a CGX-L (model 24, firmware 5.35), aligned, tracking EQ north; the replies are those
// of test_celestron_async_slew_failure.cpp. Falsified by: get_slewing() answering from the cached slew flag when the
// "L" status poll fails.
Tier3Recipe tier3_recipe_celestron_telescope() {
    auto started = std::make_shared<std::atomic<bool>>(false);
    auto responder = [started](const std::string& chunk) -> std::string {
        if (chunk.empty()) return "0#";
        switch (chunk[0]) {
            case 'K':  // echo: the check after a reply timeout (#3710)
                return chunk.substr(1, 1) + "#";
            case 'm':
                return std::string(1, static_cast<char>(24)) + "#";
            case 'V':
                return std::string("\x05\x23#");
            case 'w':
                return std::string(8, '\0') + "#";
            case 'e':
            case 'E':
            case 'z':
            case 'Z':
                return "12AB0500,20000500#";
            case 'r':
            case 'R':
            case 'b':
            case 'B':
                started->store(true);
                return "#";
            case 'L':
                return started->load() ? "1#" : "0#";
            case 'J':
                return "1#";
            case 'p':
                return "W#";
            case 't':
                return std::string("\x02#");
            case 'T':
            case 'W':
            case 'M':
                return "#";
            case 'P': {  // AUX passthrough: P len dev op ...
                const unsigned char op = chunk.size() > 3 ? static_cast<unsigned char>(chunk[3]) : 0;
                if (op == 0xFE) return std::string("\x00\x00#", 3);  // bus device firmware probe
                if (op == 0x02 || op == 0x17) {                      // MC_GOTO_FAST / MC_GOTO_SLOW
                    started->store(true);
                    return "#";
                }
                if (op == 0x13)
                    return started->load() ? std::string("\x00#", 2) : std::string("\xFF#");  // MC_SLEW_DONE
                return std::string("\xFF#");
            }
            default:
                return "0#";
        }
    };
    return tier3_mount_server_recipe("celestron_telescope", "celestron", started, responder, celestron_telescope_over);
}

// CGX: homed and tracking (the driver refuses tracking before FindHome), a goto then stays running because the fake
// stops completing motions, and the mount then stops answering. Falsified by: the slew body swallowing the failed
// motor-controller read and clearing slewing.
Tier3Recipe tier3_recipe_celestron_cgx_telescope() {
    return {[](Hosted& hosted) {
                auto& fake = t3_fake<alpacacore::test::FakeCelestronCgxMount>(hosted);
                auto& t = dynamic_cast<alpacacore::TelescopeDriver&>(*hosted.driver);
                fake.set_auto_complete_motions(true);
                t.find_home();
                const auto deadline = Clock::now() + std::chrono::seconds(10);
                while (t.get_slewing() && Clock::now() < deadline)
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                t.set_tracking(true);
                fake.set_auto_complete_motions(false);
                t.slew_to_coordinates_async(std::fmod(t.get_sidereal_time() + 23.0, 24.0), 85.0);
            },
            [](Hosted& hosted) { t3_fake<alpacacore::test::FakeCelestronCgxMount>(hosted).set_muted(true); },
            [](Hosted& hosted) { t3_fake<alpacacore::test::FakeCelestronCgxMount>(hosted).set_muted(false); },
            "FakeCelestronCgxMount::set_muted(true) mid-goto"};
}

// CGX over WiFi: homed and tracking, a goto then runs for a minute on the adapter's motor model, and the adapter then
// stops answering every request (each is swallowed, as when the adapter drops requests). Falsified by: the slew body
// taking a status read the link gave up on as arrival.
Tier3Recipe tier3_recipe_celestron_cgx_tcp_telescope() {
    using alpacacore::test::FakeCelestronAuxTcpAdapter;
    return {[](Hosted& hosted) {
                auto& adapter = t3_fake<FakeCelestronAuxTcpAdapter>(hosted);
                auto& t = dynamic_cast<alpacacore::TelescopeDriver&>(*hosted.driver);
                adapter.set_goto_duration(std::chrono::milliseconds(0));
                t.find_home();
                const auto deadline = Clock::now() + std::chrono::seconds(10);
                while (t.get_slewing() && Clock::now() < deadline)
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                t.set_tracking(true);
                adapter.set_goto_duration(std::chrono::seconds(60));
                t.slew_to_coordinates_async(std::fmod(t.get_sidereal_time() + 23.0, 24.0), 85.0);
            },
            [](Hosted& hosted) { t3_fake<FakeCelestronAuxTcpAdapter>(hosted).set_muted(true); },
            [](Hosted& hosted) { t3_fake<FakeCelestronAuxTcpAdapter>(hosted).set_muted(false); },
            "FakeCelestronAuxTcpAdapter::set_muted(true) mid-goto"};
}

// Focus motor: a GOTO stays running until complete_move(); the motor then stops answering. Falsified by: the
// move-poll treating an unanswered position read as arrival.
Tier3Recipe tier3_recipe_celestron_focuser() {
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    return t3_on_clock(
        {[](Hosted& hosted) { t3_start_focuser_move(hosted, 500); },
         [](Hosted& hosted) { t3_fake<alpacacore::test::FakeCelestronFocuser>(hosted).set_muted(true); },
         [](Hosted& hosted) { t3_fake<alpacacore::test::FakeCelestronFocuser>(hosted).set_muted(false); },
         "FakeCelestronFocuser::set_muted(true) mid-move",
         [clock](bool) {
             return host_over(std::make_shared<alpacacore::test::FakeCelestronFocuser>(),
                              [&](const alpacacore::test::FakeCelestronFocuser& f) -> std::unique_ptr<AlpacaDriver> {
                                  return alpacacore::vendor::celestron::create_celestron_focuser(0, f.slave_path(),
                                                                                                 *clock);
                              });
         }},
        DeviceType::Focuser, clock);
}
#endif

#ifdef ALPACACORE_ENABLE_SKYWATCHER
// UDP motor controller: a two-hour goto ramps on the board's axis model, so it is still running when the board stops
// answering. Falsified by: the slew task ending on a timed-out status read as if the axes had stopped.
Tier3Recipe tier3_recipe_skywatcher_telescope() {
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    return t3_on_clock(
        {[](Hosted& hosted) { t3_start_slew(hosted, 2.0, 30.0); },
         [](Hosted& hosted) { t3_fake<alpacacore::test::FakeSkyWatcherMount>(hosted).set_silent(true); },
         [](Hosted& hosted) { t3_fake<alpacacore::test::FakeSkyWatcherMount>(hosted).set_silent(false); },
         "FakeSkyWatcherMount::set_silent(true) mid-goto",
         [clock](bool) {
             return host_over(std::make_shared<alpacacore::test::FakeSkyWatcherMount>(),
                              [&](const alpacacore::test::FakeSkyWatcherMount& m) -> std::unique_ptr<AlpacaDriver> {
                                  sw::ConnectionInfo info;
                                  info.type = sw::ConnectionType::Network;
                                  info.host = "127.0.0.1";
                                  info.udp_port = m.port();
                                  info.response_timeout_ms = 250;
                                  return sw::create_skywatcher_telescope(0, info, 51.477833, -0.0015, 46.0, {}, {},
                                                                         *clock);
                              });
         }},
        DeviceType::Telescope, clock);
}

// Serial motor board (a southern site): same recipe, the board stops answering with the port open.
Tier3Recipe tier3_recipe_skywatcher_telescope_serial() {
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    return t3_on_clock(
        {[](Hosted& hosted) { t3_start_slew(hosted, 2.0, -30.0); },
         [](Hosted& hosted) { t3_fake<alpacacore::test::FakeSkyWatcherSerialBoard>(hosted).set_muted(true); },
         [](Hosted& hosted) { t3_fake<alpacacore::test::FakeSkyWatcherSerialBoard>(hosted).set_muted(false); },
         "FakeSkyWatcherSerialBoard::set_muted(true) mid-goto",
         [clock](bool) {
             return host_over(
                 std::make_shared<alpacacore::test::FakeSkyWatcherSerialBoard>(),
                 [&](const alpacacore::test::FakeSkyWatcherSerialBoard& b) -> std::unique_ptr<AlpacaDriver> {
                     sw::ConnectionInfo info;
                     info.type = sw::ConnectionType::Serial;
                     info.port_path = b.slave_path();
                     info.baud_rate = 9600;
                     info.response_timeout_ms = 300;
                     return sw::create_skywatcher_telescope(0, info, -33.856784, 151.215297, 42.0, {}, {}, *clock);
                 });
         }},
        DeviceType::Telescope, clock);
}
#endif

#ifdef ALPACACORE_ENABLE_IOPTRON
// The firmware reports "slewing" (system status 2) so the goto stays running, then every position and status read
// fails. Falsified by: the settle loop treating failed status reads as a landed goto.
Tier3Recipe tier3_recipe_ioptron_telescope() {
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    return t3_on_clock(
        {[](Hosted& hosted) {
             t3_fake<alpacacore::test::FakeIoptronMount>(hosted).set_system_status(2);
             t3_start_slew(hosted, 2.0, 30.0);
         },
         [](Hosted& hosted) { t3_fake<alpacacore::test::FakeIoptronMount>(hosted).set_fail_reads(true); },
         [](Hosted& hosted) { t3_fake<alpacacore::test::FakeIoptronMount>(hosted).set_fail_reads(false); },
         "FakeIoptronMount::set_fail_reads(true) mid-goto",
         [clock](bool) {
             auto mount = std::make_shared<alpacacore::test::FakeIoptronMount>("0012", 12.0);
             REQUIRE(mount->ok());
             return host_over(mount, [&](const alpacacore::test::FakeIoptronMount& m) -> std::unique_ptr<AlpacaDriver> {
                 alpacacore::vendor::ioptron::ConnectionInfo info;
                 info.type = alpacacore::vendor::ioptron::ConnectionType::Network;
                 info.host = "127.0.0.1";
                 info.tcp_port = m.port();
                 return alpacacore::vendor::ioptron::create_ioptron_telescope(0, info, *clock);
             });
         }},
        DeviceType::Telescope, clock);
}

// iEAF: the motor keeps reporting it is running, then the firmware stops answering. Falsified by: the move poll
// reporting IsMoving false on a failed :FI# read.
Tier3Recipe tier3_recipe_ioptron_focuser() {
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    return t3_on_clock({[](Hosted& hosted) {
                            t3_fake<alpacacore::test::FakeIoptronIeaf>(hosted).set_focuser_moving(true);
                            t3_start_focuser_move(hosted, 500);
                        },
                        [](Hosted& hosted) { t3_fake<alpacacore::test::FakeIoptronIeaf>(hosted).set_silent(true); },
                        [](Hosted& hosted) { t3_fake<alpacacore::test::FakeIoptronIeaf>(hosted).set_silent(false); },
                        "FakeIoptronIeaf::set_silent(true) mid-move",
                        [clock](bool) {
                            return host_over(
                                std::make_shared<alpacacore::test::FakeIoptronIeaf>(),
                                [&](const alpacacore::test::FakeIoptronIeaf& f) -> std::unique_ptr<AlpacaDriver> {
                                    return alpacacore::vendor::ioptron::create_ieaf_focuser(0, f.slave_path(), "ieaf",
                                                                                            *clock);
                                });
                        }},
                       DeviceType::Focuser, clock);
}

// iEFW: the wheel keeps reporting -1 (moving), then every :WP# answers a reply the wrapper cannot parse. Falsified by:
// get_position() answering a slot, not raising, when the :WP# read fails.
Tier3Recipe tier3_recipe_ioptron_filterwheel() {
    using Fake = alpacacore::test::FakeIoptronIeaf;
    return {[](Hosted& hosted) {
                t3_fake<Fake>(hosted).set_wheel_moving_polls(1 << 30);
                auto& f = dynamic_cast<alpacacore::FilterWheelDriver&>(*hosted.driver);
                f.set_position(f.get_position() == 1 ? 2 : 1);
            },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).fail_wheel_position(true); },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).fail_wheel_position(false); },
            "FakeIoptronIeaf::fail_wheel_position(true) mid-move"};
}

// iFR: a move the fake never finishes (it keeps reporting the motor running), then the unit stops answering with
// the port open. Falsified by: get_is_moving() answering false, or the move hold, on a failed status read.
Tier3Recipe tier3_recipe_ifr_focuser() {
    using Fake = alpacacore::test::FakeIoptronIfr;
    return {[](Hosted& hosted) {
                t3_fake<Fake>(hosted).set_focuser_polls(1 << 30);
                t3_start_focuser_move(hosted, 500);
            },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).set_silent(true); },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).set_silent(false); },
            "FakeIoptronIfr::set_silent(true) mid-move"};
}
Tier3Recipe tier3_recipe_ifr_rotator() {
    using Fake = alpacacore::test::FakeIoptronIfr;
    return {[](Hosted& hosted) {
                t3_fake<Fake>(hosted).set_rotator_polls(1 << 30);
                dynamic_cast<alpacacore::RotatorDriver&>(*hosted.driver).move_absolute(90.0);
            },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).set_silent(true); },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).set_silent(false); },
            "FakeIoptronIfr::set_silent(true) mid-move"};
}

// The iGuider fake for tier 3. From `start` on, before_frame_return holds each finished frame until `fail` claims it
// (then until `recover`) or, with no fault, for kHealthyDelay. `fail` sets `stalled` before it moves kHolding to
// kFaulted, and the hook moves kHolding to kReleased, so exactly one of them wins: a frame already past read_frame()'s
// stalled check never reaches the driver after the fault (the old 300 ms sleep let one through under load).
// The driver runs on `clock` (decision 0005 rule 2): `fail` moves it past the exposure deadline.
struct IGuiderT3Hold : IGuiderV4L2Hold {
    enum Phase : int { kIdle, kHolding, kReleased, kFaulted };
    alpacacore::test::FakeTaskClock clock;
    // Only a run without the fault (the no-op mutant) gets here: inside the 10.7 s deadline, so the exposure ends.
    static constexpr std::chrono::seconds kHealthyDelay{5};
    // Bounds every hold, so a case that fails before `recover` still disconnects.
    static constexpr std::chrono::seconds kHoldBound{30};
    std::atomic<int> phase{kIdle};

    void hold_frame() {
        for (const auto entered = Clock::now(); Clock::now() - entered < kHoldBound;) {
            int p = phase.load();
            if (p == kIdle || p == kReleased || (p == kFaulted && !fake.stalled.load())) return;
            if (p == kHolding && Clock::now() - entered >= kHealthyDelay && phase.compare_exchange_strong(p, kReleased))
                return;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
};

// iGuider: the stream stops during the exposure (frames held as above), and the task clock moves 11 s, past the
// exposure deadline (10.7 s for 0.02 s) and kStallTimeout (10 s), under util::kLinkStalenessBound. The deadline ends
// the exposure as failed, not only the link. Falsified by: the exposure worker waiting on read_frame() with no
// deadline, so ImageReady stays false and never raises.
Tier3Recipe tier3_recipe_iguider_camera() {
    const auto make = [](IGuiderT3Hold& s) -> std::unique_ptr<AlpacaDriver> {
        return alpacacore::vendor::ioptron::create_iguider_camera(0, "", s.v4l2, s.clock);
    };
    return {[](Hosted& hosted) {
                t3_fake<IGuiderT3Hold>(hosted).phase.store(IGuiderT3Hold::kHolding);
                t3_start_exposure(hosted, 0.02);
            },
            [](Hosted& hosted) {
                auto& s = t3_fake<IGuiderT3Hold>(hosted);
                s.fake.stalled.store(true);
                int holding = IGuiderT3Hold::kHolding;
                s.phase.compare_exchange_strong(holding, IGuiderT3Hold::kFaulted);
                s.clock.advance(std::chrono::seconds(11));
            },
            [](Hosted& hosted) { t3_fake<IGuiderT3Hold>(hosted).fake.stalled.store(false); },
            "FakeIGuiderV4L2::stalled = true mid-exposure",
            [make](bool) {
                auto s = std::make_shared<IGuiderT3Hold>();
                // Set before the stream worker starts: the hook is not locked.
                s->fake.before_frame_return = [hold = s.get()](std::int32_t) { hold->hold_frame(); };
                return host_over(s, make);
            }};
}
#endif

#ifdef ALPACACORE_ENABLE_SYNSCAN
// A SynScan V4 handset tracking, the replies those of test_synscan_async_slew_failure.cpp. Falsified by: the slew
// task clearing slewing when the "L" poll times out.
Tier3Recipe tier3_recipe_synscan_telescope() {
    auto started = std::make_shared<std::atomic<bool>>(false);
    auto responder = [started](const std::string& chunk) -> std::string {
        if (chunk.empty()) return "0#";
        switch (chunk[0]) {
            case 'K':
                return std::string(1, chunk.size() > 1 ? chunk[1] : 'K') + "#";
            case 'e':
            case 'E':
            case 'z':
            case 'Z':
                return "12AB0500,20000500#";
            case 'r':
            case 'R':
            case 'b':
            case 'B':
                started->store(true);
                return "#";
            case 'L':
                return started->load() ? "1#" : "0#";
            case 'm':
                return std::string(1, static_cast<char>(50)) + "#";
            case 't':
                return std::string("\x01#");
            case 'w':
                return std::string(8, '\0') + "#";
            case 'T':
            case 'W':
            case 'M':
            case 'P':
                return "#";
            default:
                return "0#";
        }
    };
    return tier3_mount_server_recipe("synscan_telescope", "synscan", started, responder, synscan_telescope_over);
}
#endif

#ifdef ALPACACORE_ENABLE_BISQUE
// A TheSkyX slew that never completes (IsSlewComplete keeps reading 0), then TheSkyX stops answering with the socket
// open (FakeBisqueMount::mute). The driver is on the recipe's clock, so its 8 s Slewing hold and 1 s status poll are
// stepped, never waited out. Falsified by: get_slewing() answering from slewing_cached_ without check_link_locked().
Tier3Recipe tier3_recipe_bisque_telescope() {
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    const auto mount = [](Hosted& hosted) -> alpacacore::test::FakeBisqueMount& {
        return *t3_fake<BisqueHosted>(hosted).mount;
    };
    return t3_on_clock({[mount](Hosted& hosted) {
                            mount(hosted).slew_polls_needed = 1000000;
                            // TheSkyX is not asked for the site, and SiderealTime needs it.
                            dynamic_cast<alpacacore::TelescopeDriver&>(*hosted.driver).set_site_longitude(0.0);
                            t3_start_slew_at_hour_angle(hosted, 1.0, 30.0);
                        },
                        [mount](Hosted& hosted) { mount(hosted).mute = true; },
                        [mount](Hosted& hosted) { mount(hosted).mute = false; }, "FakeBisqueMount::mute mid-slew",
                        [clock](bool) { return bisque_telescope_hosted(false, *clock); }},
                       DeviceType::Telescope, clock);
}
#endif

#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
// The tier-3 mount's GOTO speed: the slew from the pole to Dec +30 (120 degrees) takes 240 s of the recipe's clock,
// far past the 21 s the case steps, so the healthy mount keeps the GOTO running and never sends its :MM0#.
constexpr double kRainbowAstroTier3SlewDegPerSec = 0.5;

// A Rainbow Astro GOTO the healthy mount keeps running (:CL# reads 1), then the mount stops answering with the socket
// open (FakeRainbowAstroMount::set_dark: no reply, no ack, no MM frame). The driver and the fake's motion are on the
// recipe's clock, so the driver's GOTO body, its 1 s status poll and its fault latch are stepped, never waited out.
// The target is 1 h west of the meridian in the fake's own sky, not from the driver's SiderealTime: the driver reads
// SiderealTime from the mount clock, which a trusted host clock sets to the wall time at Connect, while the fake's sky
// stays on its model clock. With SiderealTime the target's altitude would depend on the time of day, and the fake
// would refuse it below the horizon.
// Falsified by: get_slewing() answering from the GOTO watch, or reporting the GOTO done, while the status poll's
// fault is latched.
Tier3Recipe tier3_recipe_rainbowastro_telescope() {
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    const auto mount = [](Hosted& hosted) -> alpacacore::test::FakeRainbowAstroMount& {
        return *t3_fake<RainbowAstroHosted>(hosted).mount;
    };
    return t3_on_clock_windows(t3_on_clock(
        {[mount](Hosted& hosted) {
             auto& t = dynamic_cast<alpacacore::TelescopeDriver&>(*hosted.driver);
             if (!t.get_tracking()) t.set_tracking(true);
             t.slew_to_coordinates_async(std::fmod(mount(hosted).motion().lst_hours() - 1.0 + 24.0, 24.0), 30.0);
         },
         [mount](Hosted& hosted) {
             REQUIRE(mount(hosted).goto_active());  // the fault lands on a GOTO the mount is running
             mount(hosted).set_dark(true);
         },
         [mount](Hosted& hosted) { mount(hosted).set_dark(false); }, "FakeRainbowAstroMount::set_dark mid-GOTO",
         [clock](bool) {
             auto motion = alpacacore::test::FakeRainbowAstroMount::motion_on(*clock);
             motion.slew_deg_per_s = kRainbowAstroTier3SlewDegPerSec;
             return rainbowastro_telescope_hosted(false, *clock, std::move(motion));
         }},
        DeviceType::Telescope, clock));
}
#endif

#ifdef ALPACACORE_ENABLE_ONSTEP
// OnStep tracking and idle, then a goto running once :MS# is accepted. Falsified by: get_slewing() reporting the cached
// :GU# state when the status read times out.
Tier3Recipe tier3_recipe_onstep_telescope() {
    auto started = std::make_shared<std::atomic<bool>>(false);
    auto mount = sweep_onstepx("NpEW180#");
    mount->set_on_command([started, m = mount.get()](const std::string& command) {
        if (command != ":MS#") return;
        started->store(true);
        m->set_status("pEW180#");  // a GOTO keeps the tracking flag
    });
    return t3_on_clock_windows(tier3_mount_server_recipe(
        "onstep_telescope", "onstep", started, alpacacore::test::onstep_responder(mount), onstep_telescope_over));
}

// A focuser move that never ends (:F1T# keeps answering 'M'), then the controller answers garbage with the socket open.
// Falsified by: onstep_focuser_driver.cpp get_is_moving() answering from the frame while the poll's fault is latched.
Tier3Recipe tier3_recipe_onstep_focuser() {
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    auto fake = std::make_shared<OnStepFocuserFake>();
    fake->endless->store(true);
    return t3_on_clock_windows(
        t3_on_clock({[](Hosted& hosted) { t3_start_focuser_move(hosted, 500); },
                     [](Hosted& hosted) { t3_fake<OnStepFocuserFake>(hosted).garbled->store(true); },
                     [](Hosted& hosted) { t3_fake<OnStepFocuserFake>(hosted).garbled->store(false); },
                     "FakeMountServer responder garbled mid-move",
                     [clock, fake](bool hold) { return onstep_focuser_hosted(hold, *clock, fake); }},
                    DeviceType::Focuser, clock));
}

// A rotator move that never ends (:rT# keeps answering 'M'), then the controller answers garbage with the socket open.
// Falsified by: onstep_rotator_driver.cpp get_is_moving() answering from the frame while the poll's fault is latched.
Tier3Recipe tier3_recipe_onstep_rotator() {
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    auto fake = std::make_shared<OnStepRotatorFake>();
    fake->endless->store(true);
    return t3_on_clock_windows(t3_on_clock(
        {[](Hosted& hosted) { dynamic_cast<alpacacore::RotatorDriver&>(*hosted.driver).move_absolute(90.0); },
         [](Hosted& hosted) { t3_fake<OnStepRotatorFake>(hosted).garbled->store(true); },
         [](Hosted& hosted) { t3_fake<OnStepRotatorFake>(hosted).garbled->store(false); },
         "FakeMountServer responder garbled mid-move",
         [clock, fake](bool hold) { return onstep_rotator_hosted(hold, *clock, fake); }},
        DeviceType::Rotator, clock));
}
#endif

#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
// PrimaLuceLab: a move the fake never finishes, then the unit stops answering with the port open, as the iFR.
// Falsified by: get_is_moving() answering false, or the move hold, on a failed status read.
Tier3Recipe tier3_recipe_primalucelab_focuser() {
    using Fake = alpacacore::test::FakePrimaLuceLab;
    return {[](Hosted& hosted) {
                t3_fake<Fake>(hosted).set_focuser_polls(1 << 30);
                t3_start_focuser_move(hosted, 500);
            },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).set_silent(true); },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).set_silent(false); },
            "FakePrimaLuceLab::set_silent(true) mid-move"};
}
Tier3Recipe tier3_recipe_primalucelab_rotator() {
    using Fake = alpacacore::test::FakePrimaLuceLab;
    return {[](Hosted& hosted) {
                t3_fake<Fake>(hosted).set_rotator_polls(1 << 30);
                dynamic_cast<alpacacore::RotatorDriver&>(*hosted.driver).move_absolute(90.0);
            },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).set_silent(true); },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).set_silent(false); },
            "FakePrimaLuceLab::set_silent(true) mid-move"};
}
#endif
#ifdef ALPACACORE_ENABLE_PEGASUSASTRO
// The motor keeps running, then every FA goes unanswered. Falsified by: get_is_moving() answering the frame while the
// poll's fault is latched (pegasusastro_rotator_driver.cpp, the module's served()).
Tier3Recipe tier3_recipe_pegasusastro_rotator() {
    using Fake = alpacacore::test::FakePegasusFalcon;
    return {[](Hosted& hosted) {
                t3_fake<Fake>(hosted).set_manual_moves(true);
                dynamic_cast<alpacacore::RotatorDriver&>(*hosted.driver).move_absolute(90.0);
            },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).set_muted(true); },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).set_muted(false); },
            "FakePegasusFalcon::set_muted(true) mid-move"};
}
#endif
#ifdef ALPACACORE_ENABLE_ASTROASIS
// Oasis: the device keeps reporting "moving", then the state poll goes unanswered. Falsified by: the status poll
// clearing IsMoving when the 0x32 read times out.
Tier3Recipe tier3_recipe_astroasis_focuser() {
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    return t3_on_clock({[](Hosted& hosted) { t3_start_focuser_move(hosted, 500); },
                        [](Hosted& hosted) {
                            auto& st = t3_fake<alpacacore::test::FakeHidState>(hosted);
                            std::lock_guard<std::mutex> lock(st.mutex);
                            st.dead = true;
                        },
                        [](Hosted& hosted) {
                            auto& st = t3_fake<alpacacore::test::FakeHidState>(hosted);
                            std::lock_guard<std::mutex> lock(st.mutex);
                            st.dead = false;
                        },
                        "FakeHidState::dead = true mid-move",
                        [clock](bool) {
                            auto state = std::make_shared<alpacacore::test::FakeHidState>();
                            Hosted hosted;
                            hosted.driver = alpacacore::vendor::astroasis::create_astroasis_focuser(
                                0, "/dev/hidraw-fake",
                                std::make_unique<alpacacore::test::LockedAstroasisHidTransport>(
                                    std::make_unique<alpacacore::test::FakeHidTransport>(state)),
                                *clock);
                            hosted.fake = state;
                            return hosted;
                        }},
                       DeviceType::Focuser, clock);
}
#endif

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
// The upstream keeps reporting its move running (the scripted move runs until finish_move()), then stops answering:
// every call times out, so three failed polls latch the fault. Falsified by: get_is_moving() answering the frame's
// value while the poll's fault is latched (remotealpaca_rotator_driver.cpp, served()).
Tier3Recipe tier3_recipe_remotealpaca_rotator() {
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    return t3_on_clock(
        {[](Hosted& hosted) { dynamic_cast<alpacacore::RotatorDriver&>(*hosted.driver).move_absolute(200.0); },
         [](Hosted& hosted) { t3_fake<RemoteUpstreamFake>(hosted).http.fail_next(1000000); },
         [](Hosted& hosted) { t3_fake<RemoteUpstreamFake>(hosted).http.fail_next(0); },
         "FakeHttpClient::fail_next() mid-move: every upstream call times out",
         [clock](bool) {
             auto upstream =
                 std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::Rotator);
             alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
             config.host = "127.0.0.1";
             config.port = 11111;
             config.poll_period = std::chrono::seconds(1);
             Hosted hosted;
             hosted.driver = alpacacore::vendor::remotealpaca::create_remotealpaca_rotator(
                 0, config, upstream->http.client(), {}, *clock);
             hosted.fake = upstream;
             return hosted;
         }},
        DeviceType::Rotator, clock);
}

// The upstream keeps exposing (the scripted exposure runs until finish_exposure()), then stops answering: every call
// times out, so three failed polls latch the fault. Falsified by: get_image_ready() answering the frame's value while
// the poll's fault is latched (remotealpaca_camera_driver.cpp, served()).
Tier3Recipe tier3_recipe_remotealpaca_camera() {
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    return t3_on_clock(
        {[](Hosted& hosted) { t3_start_exposure(hosted, 30.0); },
         [](Hosted& hosted) { t3_fake<RemoteUpstreamFake>(hosted).http.fail_next(1000000); },
         [](Hosted& hosted) { t3_fake<RemoteUpstreamFake>(hosted).http.fail_next(0); },
         "FakeHttpClient::fail_next() mid-exposure: every upstream call times out",
         [clock](bool) {
             auto upstream = std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::Camera);
             alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
             config.host = "127.0.0.1";
             config.port = 11111;
             config.poll_period = std::chrono::seconds(1);
             Hosted hosted;
             hosted.driver = alpacacore::vendor::remotealpaca::create_remotealpaca_camera(
                 0, config, upstream->http.client(), {}, *clock);
             hosted.fake = upstream;
             return hosted;
         }},
        DeviceType::Camera, clock);
}

// The upstream keeps reporting its slew running (the scripted slew runs until finish_move()), then stops answering:
// every call times out, so three failed polls latch the fault. Falsified by: get_slewing() answering the frame's
// value while the poll's fault is latched (remotealpaca_dome_driver.cpp, the module's served()).
Tier3Recipe tier3_recipe_remotealpaca_dome() {
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    return t3_on_clock(
        {[](Hosted& hosted) { dynamic_cast<alpacacore::DomeDriver&>(*hosted.driver).slew_to_azimuth(200.0); },
         [](Hosted& hosted) { t3_fake<RemoteUpstreamFake>(hosted).http.fail_next(1000000); },
         [](Hosted& hosted) { t3_fake<RemoteUpstreamFake>(hosted).http.fail_next(0); },
         "FakeHttpClient::fail_next() mid-slew: every upstream call times out",
         [clock](bool) {
             auto upstream = std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::Dome);
             alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
             config.host = "127.0.0.1";
             config.port = 11111;
             config.poll_period = std::chrono::seconds(1);
             Hosted hosted;
             hosted.driver = alpacacore::vendor::remotealpaca::create_remotealpaca_dome(
                 0, config, upstream->http.client(), {}, *clock);
             hosted.fake = upstream;
             return hosted;
         }},
        DeviceType::Dome, clock);
}
#endif

#ifdef ALPACACORE_ENABLE_GEMINI
// MyFocuserPro2: the firmware reports moving, then answers the state queries with frames the driver cannot parse,
// as a wedged firmware does. Falsified by: the IsMoving read answering false when the ":01#" reply is invalid.
Tier3Recipe tier3_recipe_gemini_focuser() {
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    return t3_on_clock(
        {[](Hosted& hosted) {
             t3_fake<alpacacore::test::FakeGeminiFocuser>(hosted).set_moving(true);
             t3_start_focuser_move(hosted, 500);
         },
         [](Hosted& hosted) { t3_fake<alpacacore::test::FakeGeminiFocuser>(hosted).set_garbage_state_replies(true); },
         [](Hosted& hosted) { t3_fake<alpacacore::test::FakeGeminiFocuser>(hosted).set_garbage_state_replies(false); },
         "FakeGeminiFocuser::set_garbage_state_replies(true) mid-move",
         [clock](bool) {
             return host_over(std::make_shared<alpacacore::test::FakeGeminiFocuser>(),
                              [&](const alpacacore::test::FakeGeminiFocuser& f) -> std::unique_ptr<AlpacaDriver> {
                                  return alpacacore::vendor::gemini::create_gemini_focuser(0, f.slave_path(), 9600,
                                                                                           *clock);
                              });
         }},
        DeviceType::Focuser, clock);
}
#endif

#ifdef ALPACACORE_ENABLE_WANDERERASTRO
// The tier-2 streamer with the task clock the wrapper's silence check reads (decision 0005 rule 2). Members are
// destroyed after the driver, the clock last.
struct WandererT3Hold {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer streamer{kWandererSfwFrame, std::chrono::milliseconds(50)};
};

// SFW: the streamed frame keeps reporting the old slot, so the move cannot land; the stream then stops with the port
// open (a hung MCU), and the task clock moves past kFilterWheelMoveSilenceMs (30 s, the limit while a commanded move
// has not reported its slot, #2145). Falsified by: Position reporting the requested slot when the stream dies.
Tier3Recipe tier3_recipe_wandererastro_filterwheel() {
    return {[](Hosted& hosted) {
                auto& f = dynamic_cast<alpacacore::FilterWheelDriver&>(*hosted.driver);
                f.set_position(f.get_position() == 1 ? 2 : 1);
            },
            [](Hosted& hosted) {
                auto& s = t3_fake<WandererT3Hold>(hosted);
                s.streamer.set_muted(true);
                // Let the reader take what was already in the pty when the mute landed, at the current virtual time.
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
                // 10 s steps, each waiting for the reader's next clock read, until the fault latches: past the 30 s
                // move limit, or a step later for each late frame that still restarted the silence window. Stopping
                // at the latch keeps the fault under 10 s old, well inside util::kLinkStalenessBound, which counts
                // from the latch.
                for (int i = 0; i < 10 && hosted.driver->get_link_fault().empty(); ++i) {
                    s.clock.advance(std::chrono::milliseconds(10001));
                    (void)s.clock.wait_for_now_calls(s.clock.now_calls() + 1, std::chrono::milliseconds(2000));
                }
            },
            [](Hosted& hosted) { t3_fake<WandererT3Hold>(hosted).streamer.set_muted(false); },
            "FakeSerialStreamer::set_muted(true) mid-move, task clock in 10 s steps to the latch",
            [](bool) {
                return host_over(std::make_shared<WandererT3Hold>(),
                                 [](WandererT3Hold& s) -> std::unique_ptr<AlpacaDriver> {
                                     return alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(
                                         0, s.streamer.slave_path(), 19200, s.clock);
                                 });
            }};
}

// A 10 degree move (2.4 s of travel) loses its motor power mid-sweep: the rotator stops with no completion report, as
// a WandererRotator with its DC supply pulled does, and the monitor's budget (twice the travel plus 5 s, 9.8 s from the
// start, on steady_clock: the driver is not on the task clock) ends with IsMoving raising the fault. Restoring the
// power never reports the stopped move. Falsified by: the move monitor reporting arrival when no report came.
Tier3Recipe tier3_recipe_wandererastro_rotator() {
    using Fake = alpacacore::test::FakeWandererRotator;
    return {[](Hosted& hosted) {
                auto& r = dynamic_cast<alpacacore::RotatorDriver&>(*hosted.driver);
                r.move_absolute(r.get_position() < 180.0 ? r.get_position() + 10.0 : r.get_position() - 10.0);
            },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).set_motor_power_off(true); },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).set_motor_power_off(false); },
            "FakeWandererRotator::set_motor_power_off(true) mid-move"};
}
#endif

[[maybe_unused]] void t3_start_filterwheel_move(Hosted& hosted) {
    auto& f = dynamic_cast<alpacacore::FilterWheelDriver&>(*hosted.driver);
    f.set_position(f.get_position() == 1 ? 2 : 1);
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
// The upstream keeps reporting its wheel turning (Position -1: the scripted move runs until finish_wheel_move()), then
// stops answering: every call times out, so three failed polls latch the fault. Falsified by: get_position()
// answering the frame's value while the poll's fault is latched (remotealpaca_filterwheel_driver.cpp, served()).
Tier3Recipe tier3_recipe_remotealpaca_filterwheel() {
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    return t3_on_clock({[](Hosted& hosted) { t3_start_filterwheel_move(hosted); },
                        [](Hosted& hosted) { t3_fake<RemoteUpstreamFake>(hosted).http.fail_next(1000000); },
                        [](Hosted& hosted) { t3_fake<RemoteUpstreamFake>(hosted).http.fail_next(0); },
                        "FakeHttpClient::fail_next() mid-move: every upstream call times out",
                        [clock](bool) {
                            auto upstream = std::make_shared<RemoteUpstreamFake>(
                                alpacacore::test::AlpacaUpstreamScript::Kind::FilterWheel);
                            alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
                            config.host = "127.0.0.1";
                            config.port = 11111;
                            config.poll_period = std::chrono::seconds(1);
                            Hosted hosted;
                            hosted.driver = alpacacore::vendor::remotealpaca::create_remotealpaca_filterwheel(
                                0, config, upstream->http.client(), {}, *clock);
                            hosted.fake = upstream;
                            return hosted;
                        }},
                       DeviceType::FilterWheel, clock);
}

// The scripted slew runs until finish_motion(), then the upstream stops answering: every call times out, so three
// failed polls latch the fault. Falsified by: get_slewing() answering the frame's value while the poll's fault is
// latched (remotealpaca_telescope_driver.cpp, served()).
Tier3Recipe tier3_recipe_remotealpaca_telescope() {
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    return t3_on_clock(
        {[](Hosted& hosted) {
             dynamic_cast<alpacacore::TelescopeDriver&>(*hosted.driver).slew_to_coordinates_async(10.0, 20.0);
         },
         [](Hosted& hosted) { t3_fake<RemoteUpstreamFake>(hosted).http.fail_next(1000000); },
         [](Hosted& hosted) { t3_fake<RemoteUpstreamFake>(hosted).http.fail_next(0); },
         "FakeHttpClient::fail_next() mid-slew: every upstream call times out",
         [clock](bool) {
             auto upstream =
                 std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::Telescope);
             upstream->script.hold_motion(true);
             alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
             config.host = "127.0.0.1";
             config.port = 11111;
             config.poll_period = std::chrono::seconds(1);
             Hosted hosted;
             hosted.driver = alpacacore::vendor::remotealpaca::create_remotealpaca_telescope(
                 0, config, upstream->http.client(), {}, *clock);
             hosted.fake = upstream;
             return hosted;
         }},
        DeviceType::Telescope, clock);
}

// The upstream keeps reporting its move running (the scripted move runs until finish_move()), then stops answering:
// every call times out, so three failed polls latch the fault. Falsified by: get_is_moving() answering the frame's
// value while the poll's fault is latched (remotealpaca_focuser_driver.cpp, served()).
Tier3Recipe tier3_recipe_remotealpaca_focuser() {
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    return t3_on_clock({[](Hosted& hosted) { t3_start_focuser_move(hosted, 500); },
                        [](Hosted& hosted) { t3_fake<RemoteUpstreamFake>(hosted).http.fail_next(1000000); },
                        [](Hosted& hosted) { t3_fake<RemoteUpstreamFake>(hosted).http.fail_next(0); },
                        "FakeHttpClient::fail_next() mid-move: every upstream call times out",
                        [clock](bool) {
                            auto upstream = std::make_shared<RemoteUpstreamFake>(
                                alpacacore::test::AlpacaUpstreamScript::Kind::Focuser);
                            alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
                            config.host = "127.0.0.1";
                            config.port = 11111;
                            config.poll_period = std::chrono::seconds(1);
                            Hosted hosted;
                            hosted.driver = alpacacore::vendor::remotealpaca::create_remotealpaca_focuser(
                                0, config, upstream->http.client(), {}, *clock);
                            hosted.fake = upstream;
                            return hosted;
                        }},
                       DeviceType::Focuser, clock);
}
#endif

// The SDK cameras expose for a minute, long enough that no driver deadline ends the exposure inside the budget.
constexpr double kTier3SdkExposureSeconds = 60.0;
// The Player One fake caps an exposure at 10 s. Its driver is on the task clock: the watchdog (9 s + 15 s grace)
// lands after the 18 s t3_on_clock steps at most before recover.
constexpr double kTier3CappedExposureSeconds = 9.0;

#ifdef ALPACACORE_ENABLE_ZWO
// An AM mount: ":MS#" is accepted and the mount then reports itself slewing (no 'N' in ":GU#") for good; the setters
// the goto sends first (site, time, target) are accepted. Falsified by: the slew status clearing Slewing when the
// ":GU#" poll goes unanswered.
Tier3Recipe tier3_recipe_zwo_telescope() {
    auto started = std::make_shared<std::atomic<bool>>(false);
    auto responder = [started](const std::string& chunk) -> std::string {
        const auto has = [&chunk](const char* command) { return chunk.find(command) != std::string::npos; };
        if (has(":GVP#")) return "AM5#";
        if (has(":GMA#")) return "012345ABCDEF#";
        if (has(":GU#")) return started->load() ? "G#" : "NG#";
        if (has(":GR#")) return "12:00:00#";
        if (has(":GD#")) return "+45*00:00#";
        if (has(":GMGE#")) return "-33*51:24&-151*12:55#";
        if (has(":GMTI#")) return "01/02/2026&03:04:05&+00:00#";
        if (has(":MS#")) {
            started->store(true);
            return "0#";
        }
        if (has(":Q#")) return "";
        return (has(":GAT") || has(":Sr") || has(":Sd") || has(":SMGE") || has(":SMTI")) ? "1#" : "0#";
    };
    return tier3_mount_server_recipe("zwo_telescope", "zwo", started, responder, zwo_telescope_over);
}

// The exposure never completes (auto_complete_exposure off) until the status reads Failed. The driver retries a failed
// exposure twice, 250 ms apart on the task clock, before it latches the failure. Falsified by: the exposure poll
// treating a Failed status as done, so ImageReady goes true on a failed exposure.
Tier3Recipe tier3_recipe_zwo_camera() {
    using Fake = alpacacore::test::FakeZWOSDK;
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    return t3_on_clock(
        {[](Hosted& hosted) {
             t3_fake<Fake>(hosted).auto_complete_exposure = false;
             t3_start_exposure(hosted, kTier3SdkExposureSeconds);
         },
         [](Hosted& hosted) {
             auto& fake = t3_fake<Fake>(hosted);
             fake.fail_every_exposure = true;
             fake.set_exposure_status(Fake::ExposureStatus::Failed);
         },
         [](Hosted& hosted) {
             auto& fake = t3_fake<Fake>(hosted);
             fake.fail_every_exposure = false;
             fake.set_exposure_status(Fake::ExposureStatus::Working);
         },
         "FakeZWOSDK::fail_every_exposure = true mid-exposure",
         [clock](bool) {
             return host_over(std::make_shared<Fake>(), [&](Fake& fake) -> std::unique_ptr<AlpacaDriver> {
                 return alpacacore::vendor::zwo::create_zwo_camera(0, fake.camera.camera_id, fake, *clock);
             });
         }},
        DeviceType::Camera, clock);
}

// The wheel reports -1 (moving) for good; then every Position read throws. Falsified by: Position answering the
// requested slot when the read fails.
Tier3Recipe tier3_recipe_zwo_filterwheel() {
    using Fake = alpacacore::test::FakeZWOEFWSDK;
    return {[](Hosted& hosted) {
                t3_fake<Fake>(hosted).moving_reads = 1 << 30;
                t3_start_filterwheel_move(hosted);
            },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).fail_reads = true; },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).fail_reads = false; },
            "FakeZWOEFWSDK::fail_reads = true mid-move"};
}

// The unit keeps reporting "moving"; then every status read throws. Falsified by: IsMoving answering false when the
// read fails.
Tier3Recipe tier3_recipe_zwo_focuser() {
    using Fake = alpacacore::test::FakeZWOEAFSDK;
    return {[](Hosted& hosted) {
                t3_fake<Fake>(hosted).moving = true;
                t3_start_focuser_move(hosted, 500);
            },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).fail_reads = true; },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).fail_reads = false; },
            "FakeZWOEAFSDK::fail_reads = true mid-move"};
}

// The rotator keeps reporting "moving"; then every status read throws. Falsified by: IsMoving answering false when
// the read fails.
Tier3Recipe tier3_recipe_zwo_rotator() {
    using Fake = alpacacore::test::FakeZWOCAASDK;
    return {[](Hosted& hosted) {
                t3_fake<Fake>(hosted).moving = true;
                dynamic_cast<alpacacore::RotatorDriver&>(*hosted.driver).move_absolute(90.0);
            },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).fail_reads = true; },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).fail_reads = false; },
            "FakeZWOCAASDK::fail_reads = true mid-move"};
}
#endif

#ifdef ALPACACORE_ENABLE_QHY
// The frame call is held (before_call on get_mem_length, the worker's first call after the trigger) until `fail`, which
// makes that call throw: the worker reports no frame buffer and the exposure fails. The hold is bounded, so a case that
// never reaches `fail` still lets the worker end. The fake answers read_directly, so the worker skips its 1 s settle
// sleep on the task clock and the raise waits on no driver timer. Falsified by: the exposure worker treating the failed
// buffer query as a finished frame.
Tier3Recipe tier3_recipe_qhy_camera() {
    auto gate = std::make_shared<std::atomic<bool>>(false);
    return {[](Hosted& hosted) { t3_start_exposure(hosted, kTier3SdkExposureSeconds); },
            [gate](Hosted& hosted) {
                t3_fake<QhySdkHold>(hosted).fake.fail_from("get_mem_length");
                gate->store(true);
            },
            [](Hosted& hosted) { t3_fake<QhySdkHold>(hosted).fake.clear_fail_from(); },
            "FakeQHYSDK::fail_from(get_mem_length) mid-exposure",
            [gate](bool) {
                auto sdk_hold = std::make_shared<QhySdkHold>();
                sdk_hold->fake.read_directly = true;
                sdk_hold->fake.before_call = [gate](const std::string& name) {
                    if (name != "get_mem_length") return;
                    const auto bound = Clock::now() + std::chrono::seconds(30);
                    while (!gate->load() && Clock::now() < bound)
                        std::this_thread::sleep_for(std::chrono::milliseconds(2));
                };
                return host_over(sdk_hold, [](QhySdkHold& s) -> std::unique_ptr<AlpacaDriver> {
                    return alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", s.sdk);
                });
            }};
}

// The CFW3 takes 8 s for the move (its reply would land then) and the driver waits 12 s for it; `fail` mutes the wheel
// at 1 s, so the reply never comes. Unmuted the move completes at 8 s, so a fault that does nothing ends the case with
// the move done. Falsified by: the wheel's move wait reporting the requested slot when the reply never arrives.
Tier3Recipe tier3_recipe_qhy_filterwheel() {
    using Fake = alpacacore::test::FakeQhyCfw3;
    return {[](Hosted& hosted) { t3_start_filterwheel_move(hosted); },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).set_muted(true); },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).set_muted(false); }, "FakeQhyCfw3::set_muted(true) mid-move",
            [](bool) {
                auto wheel = std::make_shared<Fake>();
                wheel->set_travel_ms(8000);
                return host_over(wheel, [](const Fake& f) -> std::unique_ptr<AlpacaDriver> {
                    alpacacore::vendor::qhy::Cfw3Settings settings;
                    settings.boot_timeout_ms = 150;
                    settings.reply_timeout_ms = 300;
                    settings.move_timeout_ms = 12000;
                    return alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, f.slave_path(), settings);
                });
            }};
}

// The wheel reads -1 (turning) for good once the move is ordered; then every status read throws. The driver's 15 s move
// deadline (real clock) falls inside the 20 s tier-3 budget, so a body that swallowed the read failure and kept reading
// -1 is caught only by that deadline. Falsified by: Position answering the requested slot when the read fails.
Tier3Recipe tier3_recipe_qhy_filterwheel_sdk() {
    return {[](Hosted& hosted) {
                t3_start_filterwheel_move(hosted);
                t3_fake<QhySdkHold>(hosted).fake.cfw_position_script = {-1};  // no driver thread reads the fake
            },
            [](Hosted& hosted) { t3_fake<QhySdkHold>(hosted).fake.fail_from("get_cfw_position"); },
            [](Hosted& hosted) { t3_fake<QhySdkHold>(hosted).fake.clear_fail_from(); },
            "FakeQHYSDK::fail_from(get_cfw_position) mid-move"};
}

// The Q-Focuser advances one step per position poll, so a 500-step move never ends; then the firmware goes silent.
// Falsified by: IsMoving answering false when the position poll times out.
Tier3Recipe tier3_recipe_qhy_focuser() {
    using Fake = alpacacore::test::FakeQhyQFocuser;
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    return t3_on_clock(
        {[](Hosted& hosted) {
             t3_fake<Fake>(hosted).set_steps_per_poll(1);
             t3_start_focuser_move(hosted, 500);
         },
         [](Hosted& hosted) { t3_fake<Fake>(hosted).set_muted(true); },
         [](Hosted& hosted) { t3_fake<Fake>(hosted).set_muted(false); }, "FakeQhyQFocuser::set_muted(true) mid-move",
         [clock](bool) {
             return host_over(std::make_shared<Fake>(), [&](const Fake& f) -> std::unique_ptr<AlpacaDriver> {
                 return alpacacore::vendor::qhy::create_qhy_focuser(0, f.slave_path(), {}, *clock);
             });
         }},
        DeviceType::Focuser, clock);
}
#endif

#ifdef ALPACACORE_ENABLE_SVBONY_FOCUSER
// One step per poll, so the move never ends; then the focuser goes silent. Falsified by: IsMoving answering false when
// the poll gets no reply.
Tier3Recipe tier3_recipe_svbony_focuser() {
    using Fake = alpacacore::test::FakeSvbonySv242;
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    return t3_on_clock(
        {[](Hosted& hosted) {
             t3_fake<Fake>(hosted).set_steps_per_poll(1);
             t3_start_focuser_move(hosted, 500);
         },
         [](Hosted& hosted) { t3_fake<Fake>(hosted).set_muted(true); },
         [](Hosted& hosted) { t3_fake<Fake>(hosted).set_muted(false); }, "FakeSvbonySv242::set_muted(true) mid-move",
         [clock](bool) {
             return host_over(std::make_shared<Fake>(), [&](const Fake& f) -> std::unique_ptr<AlpacaDriver> {
                 return alpacacore::vendor::svbony::create_svbony_sv242_focuser(0, f.slave_path(), *clock);
             });
         }},
        DeviceType::Focuser, clock);
}
#endif

#if defined(ALPACACORE_ENABLE_TOUPTEK) || defined(ALPACACORE_ENABLE_ALTAIR)
// The frame wait is armed to block (hold_next_wait_image, which the stream restart inside StartExposure does not
// spend); `fail` releases it with no frame delivered, so the camera reports no frame. The failed exposure keeps its
// error, so there is nothing to undo. Falsified by: the exposure thread treating a wait that returns no frame as a
// finished exposure.
Tier3Recipe tier3_recipe_toup_family_camera() {
    return {[](Hosted& hosted) {
                t3_fake<ToupTekSdkHold>(hosted).fake.hold_next_wait_image();
                t3_start_exposure(hosted, kTier3SdkExposureSeconds);
            },
            [](Hosted& hosted) { t3_fake<ToupTekSdkHold>(hosted).fake.release_wait_image(); }, [](Hosted&) {},
            "FakeToupTekSDK::release_wait_image() with no frame mid-exposure"};
}
#endif

#ifdef ALPACACORE_ENABLE_TOUPTEK
Tier3Recipe tier3_recipe_touptek_camera() { return tier3_recipe_toup_family_camera(); }
#endif

#ifdef ALPACACORE_ENABLE_TOUPTEK
// The AFW reports -1 (moving) for good; then every Position read throws. Falsified by: Position answering the
// requested slot when the read fails.
Tier3Recipe tier3_recipe_touptek_filterwheel() {
    return {[](Hosted& hosted) {
                t3_fake<ToupTekWheelHold>(hosted).fake.wheel_moving_reads = 1 << 30;
                t3_start_filterwheel_move(hosted);
            },
            [](Hosted& hosted) { t3_fake<ToupTekWheelHold>(hosted).fake.fail_from("get_filter_wheel_position"); },
            [](Hosted& hosted) { t3_fake<ToupTekWheelHold>(hosted).fake.clear_fail("get_filter_wheel_position"); },
            "FakeToupTekSDK::fail_from(\"get_filter_wheel_position\") mid-move"};
}

// The AAF reports ISMOVING for good; then every AAF read throws. Falsified by: IsMoving answering false when the
// read fails.
Tier3Recipe tier3_recipe_touptek_focuser() {
    return {[](Hosted& hosted) {
                t3_fake<ToupTekFocuserHold>(hosted).fake.aaf_moving_reads = 1 << 30;
                t3_start_focuser_move(hosted, 500);
            },
            [](Hosted& hosted) { t3_fake<ToupTekFocuserHold>(hosted).fake.fail_from("aaf_get"); },
            [](Hosted& hosted) { t3_fake<ToupTekFocuserHold>(hosted).fake.clear_fail("aaf_get"); },
            "FakeToupTekSDK::fail_from(\"aaf_get\") mid-move"};
}
#endif

#ifdef ALPACACORE_ENABLE_ALTAIR
Tier3Recipe tier3_recipe_altair_camera() { return tier3_recipe_toup_family_camera(); }
#endif

#ifdef ALPACACORE_ENABLE_SVBONY
// Every video-data read is held for up to 20 s (the exposure is running); `fail` makes the held read throw. The
// failed exposure keeps its error, so there is nothing to undo. The fake allows a 60 s exposure, so with no fault
// the driver gives up at its own deadline (exposure + 10 s), well after the recover leg ends. Falsified by: the
// exposure worker swallowing a failed video-data read and ending the exposure as a frame.
Tier3Recipe tier3_recipe_svbony_camera() {
    using Fake = alpacacore::test::FakeSVBSDK;
    return {[](Hosted& hosted) {
                auto& fake = t3_fake<Fake>(hosted);
                fake.set_max_read_wait(std::chrono::seconds(20));
                fake.block_video_data();
                t3_start_exposure(hosted, kTier3SdkExposureSeconds);
            },
            [](Hosted& hosted) {
                auto& fake = t3_fake<Fake>(hosted);
                fake.fail_next_held_read();
                fake.release_video_data();
            },
            [](Hosted&) {}, "FakeSVBSDK::fail_next_held_read() mid-exposure",
            [](bool) {
                auto sdk = std::make_shared<Fake>();
                sdk->set_exposure_max(std::chrono::seconds(static_cast<int>(kTier3SdkExposureSeconds)));
                return host_over(sdk, [](Fake& fake) -> std::unique_ptr<AlpacaDriver> {
                    return alpacacore::vendor::svbony::create_svbony_camera(0, 0, fake);
                });
            }};
}
#endif

#ifdef ALPACACORE_ENABLE_PLAYERONE
// The readiness poll reports not ready (set_image_ready(false)); then it throws. The poll waits 50 ms on the task
// clock between checks. Falsified by: the exposure worker ending the exposure when the readiness check throws.
Tier3Recipe tier3_recipe_playerone_camera() {
    using Fake = alpacacore::test::FakePlayerOneSDK;
    auto clock = std::make_shared<alpacacore::test::FakeTaskClock>();
    return t3_on_clock({[](Hosted& hosted) {
                            t3_fake<Fake>(hosted).set_image_ready(false);
                            t3_start_exposure(hosted, kTier3CappedExposureSeconds);
                        },
                        [](Hosted& hosted) { t3_fake<Fake>(hosted).set_readiness_error(true); },
                        [](Hosted& hosted) { t3_fake<Fake>(hosted).set_readiness_error(false); },
                        "FakePlayerOneSDK::set_readiness_error(true) mid-exposure",
                        [clock](bool) {
                            return host_over(std::make_shared<Fake>(),
                                             [&](Fake& fake) -> std::unique_ptr<AlpacaDriver> {
                                                 return alpacacore::vendor::playerone::create_playerone_camera(
                                                     0, 0, fake, std::chrono::seconds(15), *clock);
                                             });
                        }},
                       DeviceType::Camera, clock);
}

// The iCAM row is the same driver: the Player One camera recipe.
Tier3Recipe tier3_recipe_ioptron_camera() { return tier3_recipe_playerone_camera(); }

// The wheel reports -1 (moving) for good; then every Position read throws. Falsified by: Position answering the
// requested slot when the read fails.
Tier3Recipe tier3_recipe_playerone_filterwheel() {
    using Fake = alpacacore::test::FakePlayerOnePWSDK;
    return {[](Hosted& hosted) {
                t3_fake<Fake>(hosted).set_moving_reads(1 << 30);
                t3_start_filterwheel_move(hosted);
            },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).set_fail_reads(true); },
            [](Hosted& hosted) { t3_fake<Fake>(hosted).set_fail_reads(false); },
            "FakePlayerOnePWSDK::set_fail_reads(true) mid-move"};
}
#endif

#ifdef ALPACACORE_ENABLE_GPHOTO
// A bulb exposure (60 s, past the longest native speed) pumps events in 100 ms slices; `fail` makes the event pump
// throw, which closes the shutter and fails the exposure. Falsified by: the exposure worker publishing a frame after
// the hold throws.
Tier3Recipe tier3_recipe_gphoto_camera() {
    return {[](Hosted& hosted) { t3_start_exposure(hosted, kTier3SdkExposureSeconds); },
            [](Hosted& hosted) { t3_fake<GPhotoSdkHold>(hosted).fake.fail_from("drain_events"); },
            [](Hosted& hosted) { t3_fake<GPhotoSdkHold>(hosted).fake.clear_fail_from(); },
            "FakeGPhotoSDK::fail_from(drain_events) mid-exposure"};
}
#endif

// One X(id, status) per tier-3 recipe, under the vendor's guard. status OK: the case must pass. status DEFECT: the
// driver violates the contract today; the case carries [!shouldfail] and its Fix removes the tag.
// clang-format off
#ifdef ALPACACORE_ENABLE_CELESTRON
#define CT3_CELESTRON(X) X(celestron_telescope, OK) X(celestron_cgx_telescope, OK) X(celestron_cgx_tcp_telescope, OK) X(celestron_focuser, OK)
#else
#define CT3_CELESTRON(X)
#endif
#ifdef ALPACACORE_ENABLE_SKYWATCHER
#define CT3_SKYWATCHER(X) X(skywatcher_telescope, OK) X(skywatcher_telescope_serial, OK)
#else
#define CT3_SKYWATCHER(X)
#endif
#ifdef ALPACACORE_ENABLE_IOPTRON
#define CT3_IOPTRON(X) \
    X(ioptron_telescope, OK) X(ioptron_focuser, OK) X(ioptron_filterwheel, OK) X(iguider_camera, OK) \
    X(ifr_focuser, OK) X(ifr_rotator, OK)
#else
#define CT3_IOPTRON(X)
#endif
#ifdef ALPACACORE_ENABLE_SYNSCAN
#define CT3_SYNSCAN(X) X(synscan_telescope, OK)
#else
#define CT3_SYNSCAN(X)
#endif
#ifdef ALPACACORE_ENABLE_BISQUE
#define CT3_BISQUE(X) X(bisque_telescope, OK)
#else
#define CT3_BISQUE(X)
#endif
#ifdef ALPACACORE_ENABLE_ONSTEP
#define CT3_ONSTEP(X) X(onstep_telescope, OK) X(onstep_focuser, OK) X(onstep_rotator, OK)
#else
#define CT3_ONSTEP(X)
#endif
#ifdef ALPACACORE_ENABLE_PEGASUSASTRO
#define CT3_PEGASUSASTRO(X) X(pegasusastro_rotator, OK)
#else
#define CT3_PEGASUSASTRO(X)
#endif
#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
#define CT3_PRIMALUCELAB(X) X(primalucelab_focuser, OK) X(primalucelab_rotator, OK)
#else
#define CT3_PRIMALUCELAB(X)
#endif
#ifdef ALPACACORE_ENABLE_ASTROASIS
#define CT3_ASTROASIS(X) X(astroasis_focuser, OK)
#else
#define CT3_ASTROASIS(X)
#endif
#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#define CT3_REMOTEALPACA(X) X(remotealpaca_rotator, OK) X(remotealpaca_filterwheel, OK) X(remotealpaca_telescope, OK) X(remotealpaca_focuser, OK) X(remotealpaca_dome, OK) X(remotealpaca_camera, OK)
#else
#define CT3_REMOTEALPACA(X)
#endif
#ifdef ALPACACORE_ENABLE_GEMINI
#define CT3_GEMINI(X) X(gemini_focuser, OK)
#else
#define CT3_GEMINI(X)
#endif
#ifdef ALPACACORE_ENABLE_WANDERERASTRO
#define CT3_WANDERERASTRO(X) X(wandererastro_filterwheel, OK) X(wandererastro_rotator, OK)
#else
#define CT3_WANDERERASTRO(X)
#endif
#ifdef ALPACACORE_ENABLE_ZWO
#define CT3_ZWO(X) X(zwo_telescope, OK) X(zwo_camera, OK) X(zwo_filterwheel, OK) X(zwo_focuser, OK) X(zwo_rotator, OK)
#else
#define CT3_ZWO(X)
#endif
#ifdef ALPACACORE_ENABLE_QHY
#define CT3_QHY(X) X(qhy_camera, OK) X(qhy_filterwheel, OK) X(qhy_filterwheel_sdk, OK) X(qhy_focuser, OK)
#else
#define CT3_QHY(X)
#endif
#ifdef ALPACACORE_ENABLE_TOUPTEK
#define CT3_TOUPTEK(X) X(touptek_camera, OK) X(touptek_filterwheel, OK) X(touptek_focuser, OK)
#else
#define CT3_TOUPTEK(X)
#endif
#ifdef ALPACACORE_ENABLE_ALTAIR
#define CT3_ALTAIR(X) X(altair_camera, OK)
#else
#define CT3_ALTAIR(X)
#endif
#ifdef ALPACACORE_ENABLE_SVBONY
#define CT3_SVBONY(X) X(svbony_camera, OK)
#else
#define CT3_SVBONY(X)
#endif
#ifdef ALPACACORE_ENABLE_SVBONY_FOCUSER
#define CT3_SVBONY_FOCUSER(X) X(svbony_focuser, OK)
#else
#define CT3_SVBONY_FOCUSER(X)
#endif
#ifdef ALPACACORE_ENABLE_PLAYERONE
#define CT3_PLAYERONE(X) X(playerone_camera, OK) X(playerone_filterwheel, OK) X(ioptron_camera, OK)
#else
#define CT3_PLAYERONE(X)
#endif
#ifdef ALPACACORE_ENABLE_GPHOTO
#define CT3_GPHOTO(X) X(gphoto_camera, OK)
#else
#define CT3_GPHOTO(X)
#endif
#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
#define CT3_RAINBOWASTRO(X) X(rainbowastro_telescope, OK)
#else
#define CT3_RAINBOWASTRO(X)
#endif
#define CONTRACT_SWEEP_TIER3_HOSTS(X) \
    CT3_CELESTRON(X) \
    CT3_SYNSCAN(X) \
    CT3_BISQUE(X) \
    CT3_ONSTEP(X) \
    CT3_SKYWATCHER(X) \
    CT3_IOPTRON(X) \
    CT3_ASTROASIS(X) \
    CT3_REMOTEALPACA(X) \
    CT3_PRIMALUCELAB(X) \
    CT3_PEGASUSASTRO(X) \
    CT3_GEMINI(X) \
    CT3_WANDERERASTRO(X) \
    CT3_ZWO(X) \
    CT3_QHY(X) \
    CT3_TOUPTEK(X) \
    CT3_ALTAIR(X) \
    CT3_SVBONY(X) \
    CT3_SVBONY_FOCUSER(X) \
    CT3_PLAYERONE(X) \
    CT3_GPHOTO(X) \
    CT3_RAINBOWASTRO(X)
// clang-format on

}  // namespace

// One TEST_CASE per (entry, case). The name carries the registry id, so a
// failure and `ctest -R` both name the driver.
#define CS_CASE(id, casename, body)                                                   \
    TEST_CASE("Contract sweep - " #id " - " casename, "[contract][tier1][" #id "]") { \
        body(alpacacore::test::contract::contract_entry_##id());                      \
    }

#define CS_T1_NOTCONN(id) CS_CASE(id, "operations throw NotConnected", case_operations_throw_not_connected)
#define CS_T1_STATE(id) CS_CASE(id, "disconnected DeviceState is empty", case_device_state_empty)
#define CS_T1_IFACE(id) CS_CASE(id, "InterfaceVersion is Platform 7", case_interface_version)
#define CS_T1_DRVVER(id) CS_CASE(id, "DriverVersion is kVersion", case_driver_version)
#define CS_T1_UID(id) CS_CASE(id, "UniqueID distinct per device number", case_unique_id)
#define CS_T1_ACTION(id) CS_CASE(id, "unsupported action contract", case_unsupported_action)
#define CS_T1_ERRVOCAB(id) CS_CASE(id, "error code vocabulary", case_error_vocabulary)
// A case with a subject test is registered only for an entry that passes it, so no case runs with nothing to
// assert; the guard case below pins each subject test to the probe lists.
#define CS_CASE_IF(id, casename, body, subject)                                                              \
    void cs_t1_##body##_##id() { body(alpacacore::test::contract::contract_entry_##id()); }                  \
    const auto cs_t1_reg_##body##_##id =                                                                     \
        subject(alpacacore::test::contract::contract_entry_##id())                                           \
            ? std::make_unique<Catch::AutoReg>(                                                              \
                  Catch::makeTestInvoker(&cs_t1_##body##_##id), CATCH_INTERNAL_LINEINFO, Catch::StringRef(), \
                  Catch::NameAndTags{"Contract sweep - " #id " - " casename, "[contract][tier1][" #id "]"})  \
            : nullptr;
#define CS_T1_INVALID(id) \
    CS_CASE_IF(id, "InvalidValue precedes NotConnected", case_invalid_before_not_connected, has_invalid_subject)
#define CS_T1_CAN(id) CS_CASE_IF(id, "Can getters", case_can_getters, has_can_subject)

CONTRACT_SWEEP_ENTRIES(CS_T1_INVALID)
CONTRACT_SWEEP_ENTRIES(CS_T1_NOTCONN)
CONTRACT_SWEEP_ENTRIES(CS_T1_STATE)
CONTRACT_SWEEP_ENTRIES(CS_T1_IFACE)
CONTRACT_SWEEP_ENTRIES(CS_T1_DRVVER)
CONTRACT_SWEEP_ENTRIES(CS_T1_UID)
CONTRACT_SWEEP_ENTRIES(CS_T1_ACTION)
CONTRACT_SWEEP_ENTRIES(CS_T1_ERRVOCAB)
CONTRACT_SWEEP_ENTRIES(CS_T1_CAN)

// Non-vacuity: a tier-1 case is registered exactly for the entries that pass its subject test, and each such
// entry has a non-empty probe list (an unregistered entry states why in no_invalid_probe_reason).
void check_tier1_cases_have_a_subject() {
    std::set<std::string> registered;
    for (const auto& t : Catch::getRegistryHub().getTestCaseRegistry().getAllTests()) {
        registered.insert(t.getTestCaseInfo().name);
    }
    // Case names use the macro id, which differs from ContractEntry::id for some entries (celestron_cgx_telescope).
    [[maybe_unused]] const auto check = [&](const char* macro_id, const ContractEntry& e) {
        auto d = e.make(0);
        REQUIRE(d != nullptr);
        const std::string stem = std::string("Contract sweep - ") + macro_id + " - ";
        INFO(macro_id);
        CHECK(!invalid_value_probes(*d, e).empty() == has_invalid_subject(e));
        CHECK((registered.count(stem + "InvalidValue precedes NotConnected") == 1) == has_invalid_subject(e));
        CHECK(!can_getter_probes(*d, e).empty() == has_can_subject(e));
        CHECK((registered.count(stem + "Can getters") == 1) == has_can_subject(e));
    };
#define CS_T1_GUARD(id) check(#id, alpacacore::test::contract::contract_entry_##id());
    CONTRACT_SWEEP_ENTRIES(CS_T1_GUARD)
#undef CS_T1_GUARD
}

namespace {
// Decision 0024: a Name is the brand followed by the model, nothing appended. The brands each router vendor's
// names may start with: gphoto's camera model comes from libgphoto2 and starts with the camera's maker, so its
// list is those makers plus "GPhoto" for a camera not read yet. Compared here without util::branded_name, so a
// broken helper cannot pass its own check.
const std::vector<std::string>& name_brands_of(const std::string& vendor) {
    static const std::map<std::string, std::vector<std::string>> brands{
        {"altair", {"Altair"}},
        {"astroasis", {"Astroasis"}},
        {"bisque", {"Bisque"}},
        {"celestron", {"Celestron"}},
        {"alnitak", {"Alnitak"}},
        {"deepskydad", {"Deep Sky Dad"}},
        {"pegasusastro", {"Pegasus Astro"}},
        {"gemini", {"Gemini"}},
        {"gphoto",
         {"GPhoto", "Canon", "Nikon", "Sony", "Fuji", "Panasonic", "Olympus", "OM", "Pentax", "Leica", "Kodak", "Sigma",
          "Hasselblad"}},
        {"ifr", {"iOptron"}},
        {"iguider", {"iOptron"}},
        {"ioptron", {"iOptron", "Player One"}},  // the ioptron/camera (iCAM) entry is the Player One camera driver
        {"jackery", {"Jackery"}},
        {"conditions", {"AlpacaBridge"}},
        {"onstep", {"OnStep", "On-Step"}},
        {"openmeteo", {"Open-Meteo"}},
        {"openweather", {"OpenWeather"}},
        {"allsky", {"Allsky"}},
        {"playerone", {"Player One"}},
        {"primalucelab", {"PrimaLuceLab"}},
        {"qhy", {"QHY"}},
        {"rainbowastro", {"Rainbow Astro"}},
        // Disconnected, "Remote Alpaca ObservingConditions" or "Remote Alpaca SafetyMonitor"; connected, "Remote
        // Alpaca" and the upstream's Name.
        {"remotealpaca", {"Remote Alpaca"}},
        {"skywatcher", {"Sky-Watcher"}},
        {"svbony", {"SVBONY"}},
        {"synscan", {"Sky-Watcher"}},
        {"touptek", {"ToupTek"}},
        {"wandererastro", {"WandererAstro"}},
        {"weewx", {"WeeWX"}},
        {"zwo", {"ZWO"}},
    };
    static const std::vector<std::string> none;
    const auto it = brands.find(vendor);
    return it == brands.end() ? none : it->second;
}

void check_brand_and_model(const std::string& vendor, const std::string& name) {
    INFO(vendor << " Name \"" << name << "\"");
    const auto& brands = name_brands_of(vendor);
    CHECK_FALSE(brands.empty());  // a new vendor states its brand above
    const bool branded = std::any_of(brands.begin(), brands.end(), [&](const std::string& brand) {
        return name.size() >= brand.size() && std::equal(brand.begin(), brand.end(), name.begin(), [](char a, char b) {
                   return std::tolower(static_cast<unsigned char>(a)) == std::tolower(static_cast<unsigned char>(b));
               });
    });
    CHECK(branded);
    // A connection path, protocol or driver state goes in the Description, never after the model.
    CHECK(name.find('(') == std::string::npos);
    CHECK(name.find(',') == std::string::npos);
    CHECK(name.find(" Mount") == std::string::npos);  // the unknown-model noun is the ASCOM type, Telescope
}
}  // namespace

TEST_CASE("Contract sweep - every Name is brand and model while disconnected", "[contract][tier1][name]") {
    int seen = 0;
    for (const auto& e : alpacacore::test::contract::contract_entries()) {
        ++seen;
        auto d = e.make(0);
        REQUIRE(d != nullptr);
        INFO(e.id);
        check_brand_and_model(e.vendor, d->get_name());
    }
    INFO("entries in this build: " << seen);  // vendors-off sweeps none; "registry is not vacuous" guards the rest
}

// ASCOM: "The description length must be a maximum of 64 characters", on every device interface (issue #3922).
TEST_CASE("Contract sweep - every Description fits in 64 characters while disconnected", "[contract][tier1][name]") {
    for (const auto& e : alpacacore::test::contract::contract_entries()) {
        auto d = e.make(0);
        REQUIRE(d != nullptr);
        const std::string description = d->get_description();
        INFO(e.id << " Description \"" << description << "\"");
        CHECK_FALSE(description.empty());
        CHECK(description.size() <= 64);
    }
}

TEST_CASE("Contract sweep - filter wheels - names and offsets while disconnected", "[contract][tier1][filterwheel]") {
    int seen = 0;
    for (const auto& e : alpacacore::test::contract::contract_entries()) {
        if (e.type != DeviceType::FilterWheel) continue;
        ++seen;
        case_filterwheel_names_offsets_disconnected(e);
    }
    INFO("filter wheel entries in this build: " << seen);
}

#define CS2_CASE(id, casename, body) \
    TEST_CASE("Contract sweep tier 2 - " #id " - " casename, "[contract][tier2][" #id "]") { body(tier2_host_##id()); }
#define CS2_CONNECTING(id, kind) CS2_CASE(id, "Connecting semantics", case_t2_connecting)
#define CS2_HOOKS(id, kind) CS2_CASE(id, "firmware and SDK hooks do not block", case_t2_firmware_sdk_hooks)
#define CS2_DISCONNECT(id, kind) \
    CS2_CASE(id, "Disconnect during a connect returns at once", case_t2_disconnect_during_connect)
#define CS2_INITIATORS(id, kind) CS2_INITIATORS_##kind(id)
#define CS2_INITIATORS_TEL(id)                                                 \
    CS2_CASE(id, "Park and MoveAxis return at once", case_t2_async_initiators) \
    CS2_CASE(id, "InvalidValue wins while parked", case_t2_invalid_value_parked)
#define CS2_INITIATORS_PRB(id)
#define CS2_INITIATORS_NPR(id)
#define CS2_INITIATORS_CAM(id)
#define CS2_STATE(id, kind) CS2_CASE(id, "connected DeviceState has TimeStamp", case_t2_device_state_connected)
#define CS2_STATE_TYPES(id, kind) \
    CS2_CASE(id, "DeviceState value types match the ASCOM members", case_t2_device_state_value_types)
// Target flags: telescopes only. InvalidValue: every kind except NPR.
#define CS2_TARGETS(id, kind) CS2_TARGETS_##kind(id)
#define CS2_TARGETS_TEL(id) CS2_CASE(id, "target flags until set", case_t2_target_flags)
#define CS2_TARGETS_PRB(id)
#define CS2_TARGETS_NPR(id)
#define CS2_TARGETS_CAM(id)
#define CS2_INVALID(id, kind) CS2_INVALID_##kind(id)
#define CS2_INVALID_TEL(id) CS2_CASE(id, "InvalidValue wins while connected", case_t2_invalid_value_connected)
#define CS2_INVALID_PRB(id) CS2_INVALID_TEL(id)
#define CS2_INVALID_NPR(id)
#define CS2_INVALID_CAM(id) CS2_INVALID_TEL(id)
// Geometry and StartExposure while an exposure runs (#2259): cameras only, started through the camera's tier-3 recipe.
#define CS2_EXPOSING(id, kind) CS2_EXPOSING_##kind(id)
#define CS2_EXPOSING_TEL(id)
#define CS2_EXPOSING_PRB(id)
#define CS2_EXPOSING_NPR(id)
#define CS2_EXPOSING_CAM(id)                                                                                    \
    TEST_CASE("Contract sweep tier 2 - " #id " - InvalidValue wins and good values are refused while exposing", \
              "[contract][tier2][" #id "]") {                                                                   \
        case_t2_camera_while_exposing(tier2_host_##id(), tier3_recipe_##id());                                  \
    }
// ImageArray before an exposure: cameras only.
#define CS2_IMAGE(id, kind) CS2_IMAGE_##kind(id)
#define CS2_IMAGE_CAM(id) \
    CS2_CASE(id, "ImageArray before any exposure is asked too early", case_t2_image_array_asked_too_early)
#define CS2_IMAGE_TEL(id)
#define CS2_IMAGE_PRB(id)
#define CS2_IMAGE_NPR(id)
// LastExposure* before any image: cameras only. Every camera id is named here, so a new camera host fails to
// compile until it says whether it takes the case.
#define CS2_LASTEXP(id, kind) CS2_LASTEXP_##kind(id)
#define CS2_LASTEXP_TEL(id)
#define CS2_LASTEXP_PRB(id)
#define CS2_LASTEXP_NPR(id)
#define CS2_LASTEXP_CAM(id) CS2_LASTEXP_##id(id)
#define CS2_LASTEXP_RUN(id) \
    CS2_CASE(id, "LastExposure before any image is InvalidOperation", case_t2_last_exposure_before_image)
#define CS2_LASTEXP_zwo_camera(id) CS2_LASTEXP_RUN(id)
#define CS2_LASTEXP_qhy_camera(id) CS2_LASTEXP_RUN(id)
#define CS2_LASTEXP_iguider_camera(id) CS2_LASTEXP_RUN(id)
#define CS2_LASTEXP_svbony_camera(id) CS2_LASTEXP_RUN(id)
#define CS2_LASTEXP_playerone_camera(id) CS2_LASTEXP_RUN(id)
#define CS2_LASTEXP_ioptron_camera(id) CS2_LASTEXP_RUN(id)
#define CS2_LASTEXP_gphoto_camera(id) CS2_LASTEXP_RUN(id)
#define CS2_LASTEXP_touptek_camera(id) CS2_LASTEXP_RUN(id)
#define CS2_LASTEXP_altair_camera(id) CS2_LASTEXP_RUN(id)
#define CS2_LASTEXP_remotealpaca_camera(id) CS2_LASTEXP_RUN(id)
// Geometry writes after an exposure (#3839): cameras only.
#define CS2_KEEPIMAGE(id, kind) CS2_KEEPIMAGE_##kind(id)
#define CS2_KEEPIMAGE_CAM(id) CS2_CASE(id, "a geometry write keeps the last image", case_t2_geometry_keeps_the_image)
#define CS2_KEEPIMAGE_TEL(id)
#define CS2_KEEPIMAGE_PRB(id)
#define CS2_KEEPIMAGE_NPR(id)
// SensorName is the sensor's part or empty (#3911): cameras only.
#define CS2_SENSORNAME(id, kind) CS2_SENSORNAME_##kind(id)
#define CS2_SENSORNAME_CAM(id) CS2_CASE(id, "SensorName is not the camera model", case_t2_sensor_name_is_not_the_model)
#define CS2_SENSORNAME_TEL(id)
#define CS2_SENSORNAME_PRB(id)
#define CS2_SENSORNAME_NPR(id)
// The sensor and frame reads while disconnected (#4019): cameras only.
#define CS2_STATICREADS(id, kind) CS2_STATICREADS_##kind(id)
#define CS2_STATICREADS_CAM(id) \
    CS2_CASE(id, "sensor and frame reads need a connection", case_t2_static_reads_need_a_connection)
#define CS2_STATICREADS_TEL(id)
#define CS2_STATICREADS_PRB(id)
#define CS2_STATICREADS_NPR(id)
#define CS2_PULSEGUIDING(id, kind) CS2_PULSEGUIDING_##kind(id)
#define CS2_PULSEGUIDING_CAM(id) \
    CS2_CASE(id, "IsPulseGuiding follows CanPulseGuide", case_t2_is_pulse_guiding_follows_can)
#define CS2_PULSEGUIDING_TEL(id)
#define CS2_PULSEGUIDING_PRB(id)
#define CS2_PULSEGUIDING_NPR(id)

CONTRACT_SWEEP_TIER2_HOSTS(CS2_CONNECTING)
CONTRACT_SWEEP_TIER2_HOSTS(CS2_TARGETS)
CONTRACT_SWEEP_TIER2_HOSTS(CS2_INVALID)
CONTRACT_SWEEP_TIER2_HOSTS(CS2_STATE)
CONTRACT_SWEEP_TIER2_HOSTS(CS2_STATE_TYPES)
CONTRACT_SWEEP_TIER2_HOSTS(CS2_IMAGE)
CONTRACT_SWEEP_TIER2_HOSTS(CS2_EXPOSING)
CONTRACT_SWEEP_TIER2_HOSTS(CS2_LASTEXP)
CONTRACT_SWEEP_TIER2_HOSTS(CS2_KEEPIMAGE)
CONTRACT_SWEEP_TIER2_HOSTS(CS2_SENSORNAME)
CONTRACT_SWEEP_TIER2_HOSTS(CS2_STATICREADS)
CONTRACT_SWEEP_TIER2_HOSTS(CS2_PULSEGUIDING)
CONTRACT_SWEEP_TIER2_HOSTS(CS2_HOOKS)
CONTRACT_SWEEP_TIER2_HOSTS(CS2_DISCONNECT)
CONTRACT_SWEEP_TIER2_HOSTS(CS2_INITIATORS)

TEST_CASE("Contract sweep tier 2 - every Name is brand and model while connected", "[contract][tier2][name]") {
    int seen = 0;
#define CS2_NAME(id, kind)                                          \
    {                                                               \
        INFO("tier-2 host " #id);                                   \
        const Tier2Host h = tier2_host_##id();                      \
        Hosted hosted = connected_host(h);                          \
        check_brand_and_model(h.vendor, hosted.driver->get_name()); \
        ++seen;                                                     \
    }
    CONTRACT_SWEEP_TIER2_HOSTS(CS2_NAME)
#undef CS2_NAME
    INFO("tier-2 hosts in this build: " << seen);  // vendors-off hosts none; the roster guard pins the list
}

// Filter wheel slot data while connected and after a Disconnect (issue #1991): one rule over every wheel host,
// util::FilterWheelSlots. Connected, names and offsets have one entry per slot, a wrong length is InvalidValue and
// changes nothing, a lone uppercase token of the slot count's length expands, a lowercase one does not, and an
// empty name reads "Filter i". After a Disconnect the count is unknown and any length is accepted.
[[maybe_unused]] void case_t2_filterwheel_slot_data(const Tier2Host& h) {
    INFO(h.id << " over " << h.fake_header);
    Hosted hosted = connected_host(h);
    auto& f = dynamic_cast<alpacacore::FilterWheelDriver&>(*hosted.driver);
    const std::vector<std::string> names = f.get_names();
    const std::size_t n = names.size();
    REQUIRE(n >= 2);
    for (const auto& name : names) CHECK_FALSE(name.empty());
    const std::vector<int> offsets = f.get_focus_offsets();
    CHECK(offsets.size() == n);

    CHECK(error_code_of([&] { f.set_names(std::vector<std::string>(n - 1, "X")); }) == err::InvalidValue);
    CHECK(error_code_of([&] { f.set_focus_offsets(std::vector<int>(n + 1, 7)); }) == err::InvalidValue);
    CHECK(f.get_names() == names);
    CHECK(f.get_focus_offsets() == offsets);

    const std::string token = std::string("ABCDEFGHIJKLMNOP").substr(0, n);
    CHECK(error_code_of([&] { f.set_names({token}); }) == 0);
    std::vector<std::string> expanded;
    for (char c : token) expanded.emplace_back(1, c);
    CHECK(f.get_names() == expanded);
    std::string lower = token;
    for (char& c : lower) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    CHECK(error_code_of([&] { f.set_names({lower}); }) == err::InvalidValue);
    CHECK(f.get_names() == expanded);

    std::vector<std::string> gaps(n, "N");
    gaps[0].clear();
    gaps[n - 1].clear();
    CHECK(error_code_of([&] { f.set_names(gaps); }) == 0);
    const std::vector<std::string> read = f.get_names();
    REQUIRE(read.size() == n);
    CHECK(read[0] == "Filter 1");
    CHECK(read[n - 1] == "Filter " + std::to_string(n));

    f.set_connected(false);
    REQUIRE_FALSE(f.get_connected());
    const int names_code = error_code_of([&] { f.set_names({"A", "B"}); });
    const int offsets_code = error_code_of([&] { f.set_focus_offsets({1, 2, 3}); });
    if (std::string(h.id) == "wandererastro_filterwheel") {
        // The whole SFW lineup has 8 slots, so the count is known while disconnected (wandererastro.instructions.md).
        CHECK(names_code == err::InvalidValue);
        CHECK(offsets_code == err::InvalidValue);
    } else {
        CHECK(names_code == 0);
        CHECK(offsets_code == 0);
        CHECK(f.get_names() == std::vector<std::string>{"A", "B"});
        CHECK(f.get_focus_offsets() == std::vector<int>{1, 2, 3});
    }
}

// Falsified by: zwo_filterwheel_driver.cpp set_connected(false) calling slots_.clear_slot_count() only inside
// `if (wheel_index_.has_value())` (the sweep's ZWO wheel is opened by id, so a 2-name write after Disconnect is
// InvalidValue); or playerone_filterwheel_driver.cpp seed_slot_data() without slots_.publish_slot_count() (the
// connected Player One wheel neither checks the length nor expands the token).
TEST_CASE("Contract sweep tier 2 - filter wheels - slot data while connected", "[contract][tier2][filterwheel]") {
    int seen = 0;
#define CS2_SLOTS(id, kind)                      \
    {                                            \
        const Tier2Host h = tier2_host_##id();   \
        if (h.type == DeviceType::FilterWheel) { \
            case_t2_filterwheel_slot_data(h);    \
            ++seen;                              \
        }                                        \
    }
    CONTRACT_SWEEP_TIER2_HOSTS(CS2_SLOTS)
#undef CS2_SLOTS
    INFO("tier-2 filter wheel hosts in this build: " << seen);  // ZWO, QHY CFW3, Player One, Wanderer when all on
}

// SensorDescription while disconnected (#3922): one rule over every ObservingConditions host. Connected, each sensor
// has its description or is PropertyNotImplemented. Before the first Connect the answer is the same, or NotConnected
// from a driver that learns its sensors from the device. After a Disconnect a description stays, and any other sensor
// is PropertyNotImplemented or NotConnected.
[[maybe_unused]] void case_t2_sensor_description(const Tier2Host& h) {
    INFO(h.id << " over " << h.fake_header);
    Hosted hosted = h.connectable(false);
    auto& o = dynamic_cast<alpacacore::ObservingConditionsDriver&>(*hosted.driver);
    struct Answer {
        int code = 0;
        std::string text;
        bool operator==(const Answer&) const = default;
    };
    constexpr std::array<const char*, 13> kSensors{
        "CloudCover",     "DewPoint", "Humidity",    "Pressure",      "RainRate", "SkyBrightness", "SkyQuality",
        "SkyTemperature", "StarFWHM", "Temperature", "WindDirection", "WindGust", "WindSpeed"};
    const auto read_all = [&] {
        std::vector<Answer> answers;
        for (const char* sensor : kSensors) {
            Answer a;
            a.code = error_code_of([&] { a.text = o.get_sensor_description(sensor); });
            answers.push_back(a);
        }
        return answers;
    };
    REQUIRE_FALSE(o.get_connected());
    const auto before = read_all();
    o.set_connected(true);
    REQUIRE(o.get_connected());
    const auto connected = read_all();
    o.set_connected(false);
    REQUIRE_FALSE(o.get_connected());
    const auto after = read_all();
    int described = 0;
    for (std::size_t i = 0; i < kSensors.size(); ++i) {
        INFO(kSensors[i]);
        CAPTURE(before[i].code, connected[i].code, after[i].code);
        CHECK((connected[i].code == 0 || connected[i].code == err::PropertyNotImplemented));
        CHECK((before[i] == connected[i] || before[i].code == err::NotConnected));
        if (connected[i].code == 0) {
            ++described;
            CHECK_FALSE(connected[i].text.empty());
            CHECK(after[i] == connected[i]);
        } else {
            CHECK((after[i].code == err::PropertyNotImplemented || after[i].code == err::NotConnected));
        }
    }
    CHECK(described > 0);
}

TEST_CASE("Contract sweep tier 2 - weather devices - SensorDescription while disconnected",
          "[contract][tier2][observingconditions]") {
    int seen = 0;
#define CS2_SENSORDESC(id, kind)                         \
    {                                                    \
        const Tier2Host h = tier2_host_##id();           \
        if (h.type == DeviceType::ObservingConditions) { \
            case_t2_sensor_description(h);               \
            ++seen;                                      \
        }                                                \
    }
    CONTRACT_SWEEP_TIER2_HOSTS(CS2_SENSORDESC)
#undef CS2_SENSORDESC
    INFO("tier-2 weather hosts in this build: " << seen);
}

#define CT3_CASE_TAGS_OK "[contract][tier3]"
#define CT3_CASE_TAGS_DEFECT "[contract][tier3][!shouldfail]"
// Generated from CONTRACT_SWEEP_TIER3_HOSTS rows, like the tier-1 and tier-2 cases; each recipe names its mutation.
#define CT3_NAME(id) "Contract sweep tier 3 - " #id " - failure after start is never a clean completion"
#define CT3_CASE(id, status)                                                 \
    TEST_CASE(CT3_NAME(id), CT3_CASE_TAGS_##status "[" #id "]") {            \
        case_t3_failure_after_start(tier2_host_##id(), tier3_recipe_##id()); \
    }
CONTRACT_SWEEP_TIER3_HOSTS(CT3_CASE)

// Non-vacuity guard for tier 3: every tier-2 host of a type with an asynchronous completion property (camera,
// telescope, focuser, rotator, filter wheel) has a tier-3 recipe with a start, a fault, its undo and a description, and
// no other host has one. A host of those types with no recipe is a fake no case ever fails mid-operation. Run from the
// tier-2 roster guard below, as check_tier1_cases_have_a_subject() is from the tier-1 one.
void check_tier3_hosts_have_a_recipe() {
    std::map<std::string, Tier3Recipe> recipes;
#define CT3_PUSH(id, status) CHECK(recipes.emplace(#id, tier3_recipe_##id()).second);
    CONTRACT_SWEEP_TIER3_HOSTS(CT3_PUSH)
#undef CT3_PUSH
    std::set<std::string> hosted_ids;
#define CT3_HOST(id, kind)                                         \
    {                                                              \
        const Tier2Host h = tier2_host_##id();                     \
        hosted_ids.insert(#id);                                    \
        INFO("tier-2 host " #id);                                  \
        CHECK((recipes.count(#id) == 1) == is_tier3_type(h.type)); \
    }
    CONTRACT_SWEEP_TIER2_HOSTS(CT3_HOST)
#undef CT3_HOST
    for (const auto& [id, r] : recipes) {
        INFO("tier-3 recipe " << id);
        CHECK(hosted_ids.count(id) == 1);
        CHECK(static_cast<bool>(r.start));
        CHECK(static_cast<bool>(r.fail));
        CHECK(static_cast<bool>(r.recover));
        CHECK((r.fault != nullptr && std::string(r.fault).size() > 0));
    }
}

// The same for the lost link cases (issue #4020), at the end of this file with their lists.
void check_link_loss_hosts();

// Non-vacuity guard for tier 2. The roster stays a literal three-field array (docs-drift check 13 parses
// it), so the connect recipes live in CONTRACT_SWEEP_TIER2_HOSTS; this pins the two to each other in both
// directions. A roster row without a host would be a fake no case ever connects to, and a host without a
// row would be a fake that check 13 never sees.
TEST_CASE("Contract sweep tier 2 - hosts match kFakeConnectableRoster", "[contract][tier2][contract-sweep-guard]") {
    check_tier3_hosts_have_a_recipe();
    check_link_loss_hosts();
    using alpacacore::test::contract::kFakeConnectableRoster;
    std::vector<Tier2Host> hosts;
    std::vector<std::string> kinds;
#define CS2_PUSH(id, kind)              \
    hosts.push_back(tier2_host_##id()); \
    kinds.push_back(#kind);
    CONTRACT_SWEEP_TIER2_HOSTS(CS2_PUSH)
#undef CS2_PUSH

    // Vendors this build compiles in that have a roster row.
    std::set<std::string> enabled;
#define CS2_ENABLED(name) enabled.insert(name);
#ifdef ALPACACORE_ENABLE_ZWO
    CS2_ENABLED("zwo")
#endif
#ifdef ALPACACORE_ENABLE_CELESTRON
    CS2_ENABLED("celestron")
#endif
#ifdef ALPACACORE_ENABLE_SYNSCAN
    CS2_ENABLED("synscan")
#endif
#ifdef ALPACACORE_ENABLE_BISQUE
    CS2_ENABLED("bisque")
#endif
#ifdef ALPACACORE_ENABLE_ONSTEP
    CS2_ENABLED("onstep")
#endif
#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
    CS2_ENABLED("rainbowastro")
#endif
#ifdef ALPACACORE_ENABLE_SKYWATCHER
    CS2_ENABLED("skywatcher")
#endif
#ifdef ALPACACORE_ENABLE_IOPTRON
    CS2_ENABLED("ioptron")
    CS2_ENABLED("iguider")  // the iGuider camera's own catalog vendor, built by the iOptron option
    CS2_ENABLED("ifr")      // the iFR focuser-rotator's own catalog vendor, built by the iOptron option
#endif
#ifdef ALPACACORE_ENABLE_JACKERY
    CS2_ENABLED("jackery")
#endif
#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
    CS2_ENABLED("primalucelab")
#endif
#ifdef ALPACACORE_ENABLE_ASTROASIS
    CS2_ENABLED("astroasis")
#endif
#ifdef ALPACACORE_ENABLE_REMOTEALPACA
    CS2_ENABLED("remotealpaca")
#endif
#ifdef ALPACACORE_ENABLE_WEEWX
    CS2_ENABLED("weewx")
#endif
#ifdef ALPACACORE_ENABLE_OPENMETEO
    CS2_ENABLED("openmeteo")
#endif
#ifdef ALPACACORE_ENABLE_OPENWEATHER
    CS2_ENABLED("openweather")
#endif
#ifdef ALPACACORE_ENABLE_ALLSKY
    CS2_ENABLED("allsky")
#endif
#ifdef ALPACACORE_ENABLE_PEGASUSASTRO
    CS2_ENABLED("pegasusastro")
#endif
#ifdef ALPACACORE_ENABLE_ALNITAK
    CS2_ENABLED("alnitak")
#endif
#ifdef ALPACACORE_ENABLE_DEEPSKYDAD
    CS2_ENABLED("deepskydad")
#endif
#ifdef ALPACACORE_ENABLE_GEMINI
    CS2_ENABLED("gemini")
#endif
#ifdef ALPACACORE_ENABLE_QHY
    CS2_ENABLED("qhy")
#endif
#ifdef ALPACACORE_ENABLE_TOUPTEK
    CS2_ENABLED("touptek")
#endif
#ifdef ALPACACORE_ENABLE_ALTAIR
    CS2_ENABLED("altair")
#endif
#if defined(ALPACACORE_ENABLE_SVBONY) || defined(ALPACACORE_ENABLE_SVBONY_POWER) || \
    defined(ALPACACORE_ENABLE_SVBONY_FOCUSER)
    CS2_ENABLED("svbony")
#endif
#ifdef ALPACACORE_ENABLE_PLAYERONE
    CS2_ENABLED("playerone")
#endif
#ifdef ALPACACORE_ENABLE_GPHOTO
    CS2_ENABLED("gphoto")
#endif
#ifdef ALPACACORE_ENABLE_WANDERERASTRO
    CS2_ENABLED("wandererastro")
#endif
#undef CS2_ENABLED
    // A vendors-off build compiles no fake and so has no host; a build with any of them must have hosts.
    if (!enabled.empty()) REQUIRE_FALSE(hosts.empty());

    // The iCAM is catalogued as iOptron but compiled by the Player One option in either partial build.
    const auto compiled_id = [&](const std::string& id) {
        if (id == "ioptron_camera") return enabled.contains("playerone");
            // The SVBONY cameras and the SV241 power box and the SV242 focuser are built by three options under one
            // catalog vendor.
#ifndef ALPACACORE_ENABLE_SVBONY
        if (id == "svbony_camera") return false;
#endif
#ifndef ALPACACORE_ENABLE_SVBONY_POWER
        if (id == "svbony_switch") return false;
#endif
#ifndef ALPACACORE_ENABLE_SVBONY_FOCUSER
        if (id == "svbony_focuser") return false;
#endif
        return std::any_of(enabled.begin(), enabled.end(),
                           [&](const std::string& vendor) { return id.starts_with(vendor + "_"); });
    };
    using Row = std::tuple<std::string, std::string, std::string>;
    std::multiset<Row> from_roster;
    for (const auto& row : kFakeConnectableRoster) {
#ifndef ALPACACORE_TOUPTEK_STELLAVITA
        // The StellaVita switch is compiled only with libgpiod, so a ToupTek build without it has no such host.
        if (std::string(row.fake_header) == "fake_touptek_powerbox_sdk.h") continue;
#endif
#ifndef ALPACACORE_IOPTRON_POWERBOX
        // Same for the iMate PowerBox.
        if (std::string(row.fake_header) == "fake_ioptron_gpio.h") continue;
#endif
        if (compiled_id(std::string(row.vendor) + "_" + row.device_type))
            from_roster.emplace(row.vendor, row.device_type, row.fake_header);
    }
    std::multiset<Row> from_hosts;
    std::set<std::string> registry_ids;
    for (const auto& e : alpacacore::test::contract::contract_entries()) registry_ids.insert(e.id);
    std::set<std::string> host_ids;
    for (std::size_t i = 0; i < hosts.size(); ++i) {
        const auto& h = hosts[i];
        from_hosts.emplace(h.vendor, h.device_type, h.fake_header);
        INFO("host " << h.id);
        CHECK(host_ids.insert(h.id).second);
        CHECK(std::string(h.id).rfind(std::string(h.vendor) + "_" + h.device_type, 0) == 0);
        CHECK(registry_ids.count(h.hosts_registry_id) == 1);
        CHECK(static_cast<bool>(h.connectable));
        // The registration kind must match the host, so no case is registered where it asserts nothing.
        const std::string& kind = kinds[i];
        CHECK((kind == "TEL") == (h.type == DeviceType::Telescope));
        CHECK((kind == "CAM") == (h.type == DeviceType::Camera));
        const bool no_probe_kind = kind == "NPR";
        const bool states_no_probe =
            std::string(alpacacore::test::contract::invalid_probe_reason_for(h.type)).size() > 0;
        CHECK(states_no_probe == no_probe_kind);
        if (h.connectable) {
            Hosted probe_host = h.connectable(false);
            REQUIRE(probe_host.driver != nullptr);
            CHECK(invalid_value_probes(*probe_host.driver, h.type).empty() == no_probe_kind);
        }
        CHECK((h.can_hold_connect ||
               (h.connecting_unobservable != nullptr && std::string(h.connecting_unobservable).size() > 0)));
        CHECK(
            ((h.park_unavailable == nullptr && h.move_axis_unavailable == nullptr) || h.type == DeviceType::Telescope));
        CHECK((h.move_axis_unavailable == nullptr || std::string(h.move_axis_unavailable).size() > 0));
        CHECK((h.park_unavailable == nullptr || std::string(h.park_unavailable).size() > 0));
        CHECK((h.park_waits_for_mount == nullptr || h.type == DeviceType::Telescope));
        CHECK((h.at_park_unreachable == nullptr || h.type == DeviceType::Telescope));
        CHECK((static_cast<bool>(h.failing) || std::string(h.failing_unavailable).size() > 0));
    }
    // #2257: every kProbeExemptions row names a real entry or host id of a compiled vendor and a real probe of that
    // id's device type (#2259: camera rows too), so a renamed probe or a mistyped id cannot leave a row that silently
    // matches nothing. Every kExposingRefusalExemptions row names a camera host and one of its good-value probes.
    std::map<std::string, DeviceType> id_types;
    std::map<DeviceType, std::set<std::string>> probe_names;
    std::set<std::string> refusal_names;
    for (const auto& e : alpacacore::test::contract::contract_entries()) {
        id_types.emplace(e.id, e.type);
        if (probe_names.count(e.type) != 0) continue;
        auto d = e.make(0);
        REQUIRE(d != nullptr);
        auto& names = probe_names[e.type];
        for (const auto& [name, fn] : invalid_value_probes(*d, e.type)) names.insert(name);
        if (e.type == DeviceType::Camera) {
            for (const auto& [name, fn] : camera_device_probes(*d)) names.insert(name);
            names.insert(camera_frame_beyond_sensor_probe(*d).first);
            for (const auto& [name, fn] : camera_exposing_refusal_probes(*d, CameraGoodValues{}))
                refusal_names.insert(name);
        }
    }
    for (const auto& h : hosts) id_types.emplace(h.id, h.type);
    // #2360: a row is matched against the id list of its state, so it must name an id in that list: a disconnected
    // probe looks up ContractEntry::id, a connected, parked or exposing one Tier2Host::id, and a parked row's host must
    // be a telescope that reaches AtPark (the parked case is registered for telescopes only and returns early
    // otherwise). check_invalid_value_probe takes the first matching row, so a second row with the same id, state and
    // probe would never be read.
    std::set<std::string> parked_host_ids;
    for (const auto& h : hosts) {
        if (h.type == DeviceType::Telescope && h.park_unavailable == nullptr && h.at_park_unreachable == nullptr) {
            parked_host_ids.insert(h.id);
        }
    }
    std::set<std::tuple<std::string, ProbeState, std::string>> probe_rows;
    for (const auto& x : kProbeExemptions) {
        const std::string id = x.id;
        INFO("kProbeExemptions row " << id << " " << probe_state_name(x.state) << " " << x.probe);
        CHECK(probe_rows.emplace(id, x.state, x.probe).second);
        if (!compiled_id(id)) continue;  // that vendor is not compiled in
        if (x.state == kOff) {
            CHECK(registry_ids.count(id) == 1);
        } else {
            CHECK(host_ids.count(id) == 1);
        }
        CHECK((x.state != kParked || parked_host_ids.count(id) == 1));
        const auto type = id_types.find(id);
        REQUIRE(type != id_types.end());
        CHECK(probe_names[type->second].count(x.probe) == 1);
        CHECK((x.state != kExposing || type->second == DeviceType::Camera));
        CHECK(std::string(x.reason).size() > 0);
    }
    std::set<std::pair<std::string, std::string>> refusal_rows;
    for (const auto& x : kExposingRefusalExemptions) {
        const std::string id = x.id;
        INFO("kExposingRefusalExemptions row " << id << " " << x.probe);
        CHECK(refusal_rows.emplace(id, x.probe).second);
        if (!compiled_id(id)) continue;
        CHECK(host_ids.count(id) == 1);
        const auto type = id_types.find(id);
        CHECK((type != id_types.end() && type->second == DeviceType::Camera));
        CHECK(refusal_names.count(x.probe) == 1);
        CHECK(std::string(x.reason).size() > 0);
    }
    for (const auto& r : from_roster) {
        INFO("roster row {" << std::get<0>(r) << ", " << std::get<1>(r) << ", " << std::get<2>(r)
                            << "} has no tier-2 host in CONTRACT_SWEEP_TIER2_HOSTS");
        CHECK(from_hosts.count(r) == from_roster.count(r));
    }
    for (const auto& r : from_hosts) {
        INFO("tier-2 host {" << std::get<0>(r) << ", " << std::get<1>(r) << ", " << std::get<2>(r)
                             << "} has no kFakeConnectableRoster row");
        CHECK(from_roster.count(r) == from_hosts.count(r));
    }
}

// Catalog pairs (fork #71): the built-in catalog itself says which (vendor, device type) pairs this
// build constructs, so scripts/check_contract_sweep.py no longer parses *_catalog.cpp for them. A
// descriptor is `available` when its vendor's factory is built in, which is also when that vendor's
// registry entries compile.
namespace {

using CatalogPair = std::pair<std::string, std::string>;  // (vendor, router deviceType string)

std::vector<alpacacore::catalog::DescriptorView> builtin_catalog_views(alpacacore::catalog::DeviceCatalog& catalog) {
    alpacacore::catalog::register_builtin_schemas(catalog);
    alpacacore::catalog::register_builtin_factories(catalog);
    return catalog.describe();
}

CatalogPair catalog_pair(const alpacacore::catalog::DescriptorView& view) {
    std::string type = alpacacore::device_type_to_string(view.key.type);
    std::transform(type.begin(), type.end(), type.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return {view.key.vendor, type};
}

}  // namespace

TEST_CASE("Contract sweep - every available catalog descriptor has a registry entry",
          "[contract][contract-sweep-guard]") {
    alpacacore::catalog::DeviceCatalog catalog;
    const auto views = builtin_catalog_views(catalog);
    std::set<CatalogPair> registered;
    for (const auto& e : alpacacore::test::contract::contract_entries()) registered.insert({e.vendor, e.device_type});
    std::set<std::string> described_vendors;
    for (const auto& v : views) described_vendors.insert(v.key.vendor);

    std::size_t compared = 0;
    for (const auto& v : views) {
        if (!v.available) continue;
        ++compared;
        const CatalogPair pair = catalog_pair(v);
        INFO("the catalog constructs " << pair.first << "/" << pair.second << " but contract_sweep.h has no X("
                                       << pair.first << "_" << pair.second << ") entry");
        CHECK(registered.count(pair) == 1);
    }
    // Not vacuous: a build whose registry holds a catalog vendor's entries has that vendor's factory, so
    // at least one view was compared (zero means register_builtin_factories() compiled empty).
    const bool catalog_vendor_built = std::any_of(registered.begin(), registered.end(), [&](const CatalogPair& p) {
        return described_vendors.count(p.first) == 1;
    });
    if (catalog_vendor_built) CHECK(compared > 0);
}

// The reverse direction, which the gate's ORPHAN ENTRY rule no longer covers for catalog vendors: a
// registry entry whose vendor has descriptors or factories names one of them. A vendor counts by its
// factories too, so dropping its whole schema registration leaves its entries checked, not skipped.
// ZWO's camera was the last pair of a catalog vendor still built by a router arm (open-astro#999), so
// every entry of a catalog vendor is expected to have a descriptor.
TEST_CASE("Contract sweep - every registry entry of a catalog vendor has a descriptor",
          "[contract][contract-sweep-guard]") {
    alpacacore::catalog::DeviceCatalog catalog;
    const auto views = builtin_catalog_views(catalog);
    std::set<CatalogPair> described;
    std::set<std::string> catalog_vendors;
    for (const auto& v : views) {
        described.insert(catalog_pair(v));
        catalog_vendors.insert(v.key.vendor);
    }
    for (const auto& k : catalog.factory_keys()) catalog_vendors.insert(k.vendor);
    for (const auto& e : alpacacore::test::contract::contract_entries()) {
        if (catalog_vendors.count(e.vendor) == 0) continue;
        INFO(e.id << " is in the registry but the catalog has no " << e.vendor << "/" << e.device_type
                  << " descriptor");
        CHECK(described.count({e.vendor, e.device_type}) == 1);
    }
}

// Non-vacuity guard. The vendor ALPACACORE_ENABLE_<V> macros are not inherited
// from the vendor targets: tests/CMakeLists.txt must define them for
// alpacacore_tests, or the registry compiles to nothing and every case above
// silently disappears. Each macro that IS defined must contribute an entry.
TEST_CASE("Contract sweep - registry is not vacuous", "[contract][contract-sweep-guard]") {
    check_tier1_cases_have_a_subject();
    const auto entries = alpacacore::test::contract::contract_entries();
    std::set<std::string> vendors;
    std::set<std::string> ids;
    for (const auto& e : entries) {
        vendors.insert(e.vendor);
        CHECK(ids.insert(e.id).second);
        // A second backend behind one router pair carries a suffix: "<vendor>_<devicetype>_<backend>".
        CHECK(std::string(e.id).rfind(std::string(e.vendor) + "_" + e.device_type, 0) == 0);
        {
            const std::string src = e.source;
            INFO(e.id << " source must name its basis: protocol document, hardware run or assumption");
            CHECK((src.find("protocol document") != std::string::npos ||
                   src.find("hardware run") != std::string::npos || src.find("assumption") != std::string::npos));
        }
    }
#define CS_EXPECT_VENDOR(macro, name)                                                       \
    do {                                                                                    \
        INFO("ALPACACORE_ENABLE_" macro " is defined but no " name " entry is registered"); \
        CHECK(vendors.count(name) == 1);                                                    \
    } while (0)
#ifdef ALPACACORE_ENABLE_ZWO
    CS_EXPECT_VENDOR("ZWO", "zwo");
#endif
#ifdef ALPACACORE_ENABLE_QHY
    CS_EXPECT_VENDOR("QHY", "qhy");
#endif
#ifdef ALPACACORE_ENABLE_IOPTRON
    CS_EXPECT_VENDOR("IOPTRON", "ioptron");
#endif
#ifdef ALPACACORE_ENABLE_JACKERY
    CS_EXPECT_VENDOR("JACKERY", "jackery");
#endif
#ifdef ALPACACORE_ENABLE_CONDITIONS
    CS_EXPECT_VENDOR("CONDITIONS", "conditions");
#endif
#ifdef ALPACACORE_ENABLE_SYNSCAN
    CS_EXPECT_VENDOR("SYNSCAN", "synscan");
#endif
#ifdef ALPACACORE_ENABLE_SKYWATCHER
    CS_EXPECT_VENDOR("SKYWATCHER", "skywatcher");
#endif
#ifdef ALPACACORE_ENABLE_ONSTEP
    CS_EXPECT_VENDOR("ONSTEP", "onstep");
#endif
#ifdef ALPACACORE_ENABLE_WEEWX
    CS_EXPECT_VENDOR("WEEWX", "weewx");
#endif
#ifdef ALPACACORE_ENABLE_OPENMETEO
    CS_EXPECT_VENDOR("OPENMETEO", "openmeteo");
#endif
#ifdef ALPACACORE_ENABLE_OPENWEATHER
    CS_EXPECT_VENDOR("OPENWEATHER", "openweather");
#endif
#ifdef ALPACACORE_ENABLE_ALLSKY
    CS_EXPECT_VENDOR("ALLSKY", "allsky");
#endif
#ifdef ALPACACORE_ENABLE_REMOTEALPACA
    CS_EXPECT_VENDOR("REMOTEALPACA", "remotealpaca");
#endif
#ifdef ALPACACORE_ENABLE_GEMINI
    CS_EXPECT_VENDOR("GEMINI", "gemini");
#endif
#ifdef ALPACACORE_ENABLE_SVBONY
    CS_EXPECT_VENDOR("SVBONY", "svbony");
#endif
#ifdef ALPACACORE_ENABLE_SVBONY_POWER
    CS_EXPECT_VENDOR("SVBONY_POWER", "svbony");
#endif
#ifdef ALPACACORE_ENABLE_SVBONY_FOCUSER
    CS_EXPECT_VENDOR("SVBONY_FOCUSER", "svbony");
#endif
#ifdef ALPACACORE_ENABLE_CELESTRON
    CS_EXPECT_VENDOR("CELESTRON", "celestron");
#endif
#ifdef ALPACACORE_ENABLE_BISQUE
    CS_EXPECT_VENDOR("BISQUE", "bisque");
#endif
#ifdef ALPACACORE_ENABLE_TOUPTEK
    CS_EXPECT_VENDOR("TOUPTEK", "touptek");
#endif
#ifdef ALPACACORE_ENABLE_PLAYERONE
    CS_EXPECT_VENDOR("PLAYERONE", "playerone");
#endif
#ifdef ALPACACORE_ENABLE_WANDERERASTRO
    CS_EXPECT_VENDOR("WANDERERASTRO", "wandererastro");
#endif
#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
    CS_EXPECT_VENDOR("PRIMALUCELAB", "primalucelab");
#endif
#ifdef ALPACACORE_ENABLE_ASTROASIS
    CS_EXPECT_VENDOR("ASTROASIS", "astroasis");
#endif
#ifdef ALPACACORE_ENABLE_GPHOTO
    CS_EXPECT_VENDOR("GPHOTO", "gphoto");
#endif
#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
    CS_EXPECT_VENDOR("RAINBOWASTRO", "rainbowastro");
#endif
#undef CS_EXPECT_VENDOR
    // Entries under a second macro: the vendor check above passes without them, so pin the entry itself.
#if defined(ALPACACORE_ENABLE_IOPTRON) && defined(ALPACACORE_IOPTRON_POWERBOX)
    CHECK(ids.count("ioptron_switch") == 1);
#endif
#if defined(ALPACACORE_ENABLE_TOUPTEK) && defined(ALPACACORE_TOUPTEK_STELLAVITA)
    CHECK(ids.count("touptek_switch") == 1);
#endif
}

// Snapshot adopters (decision 0010 rule 6, issue #1443): "stale alone never refuses". For every driver whose
// Adoption row is `adopted`, the cases below connect over the driver's fake on a FakeTaskClock, let the
// connect's frame publish, hold the device so no newer frame comes, and move the task clock.
//  - Past the snapshot max_age (largest is 8 s, the Jackery drivers) and under util::kLinkStalenessBound (30 s)
//    with no fault latched: Connected stays true, no link fault is reported, every snapshot-served getter
//    still returns the value it returned before (within kSnapshotValueMargin), and DeviceState still lists
//    the frame.
//  - Past the bound (decision 0009): every one of the same getters throws NotConnected, Connected reads false
//    and DeviceState is empty.
// How the frame is held differs by backend and each rig says where it comes from: a telescope with a poll
// pause seam pauses its poll (no failed poll, so no latch); a focuser fake is muted or made to answer garbage
// so the one poll the clock step wakes fails, which stays under every latch threshold.
// The loss case fails kSnapshotLatchPolls polls (a latch needs three where an adopter has one), then passes the
// bound: SynScan, OnStep, Celestron (telescope and CGX) and Bisque lose the link from the latched fault's age;
// Sky-Watcher, QHY and Astroasis also from the age of the frame.
// The roster is kSnapshotAdopterRoster (contract_sweep.h); rule 6 of scripts/check_contract_sweep.py holds it,
// and the hooks below, to the ADR table.
namespace {

using alpacacore::test::FakeTaskClock;
namespace snap_chrono = std::chrono;

constexpr snap_chrono::seconds kSnapshotStaleStep{10};  // above every max_age (<= 8 s), far under the 30 s bound
// Loss (decision 0009) is a latched fault that has stood for util::kLinkStalenessBound, or (Sky-Watcher, QHY,
// Astroasis) a frame that old: the poll fails on each of kSnapshotLatchPolls one-second steps (the adopters with
// a latch threshold use three), then the clock passes the bound.
constexpr int kSnapshotLatchPolls = 4;
constexpr snap_chrono::seconds kSnapshotLostStep{31};
static_assert(kSnapshotStaleStep < alpacacore::util::kLinkStalenessBound);
static_assert(kSnapshotLostStep > alpacacore::util::kLinkStalenessBound);
constexpr snap_chrono::milliseconds kSnapshotBound{10000};

// One connected adopter with its fake and clock. Members are destroyed in reverse order: the driver first.
struct SnapshotRig {
    std::shared_ptr<void> fake;
    std::shared_ptr<FakeTaskClock> clock = std::make_shared<FakeTaskClock>();
    std::unique_ptr<AlpacaDriver> driver;
    // Keeps newer frames from arriving without a failed poll (pauses the poll) or by muting the fake; runs after
    // the baseline reads.
    std::function<void()> hold_frame;
    // The loss case: the device stops answering and the poll runs on (a paused poll never notices a loss).
    // Empty means hold_frame already does that.
    std::function<void()> lose_link;
    // Optional: one direct poll tick after the clock passed the bound, for backends whose loss is noticed there.
    std::function<void()> tick;
    // Getter names left out; the rig that fills it says why next to the assignment.
    std::vector<std::string> left_out;
    // Getters that past the link-loss bound answer this value without throwing instead of NotConnected, each a rule
    // of decision 0009 (rule 3: a SafetyMonitor's IsSafe reads false). The value must differ from the baseline's, so
    // the answer is not the frame served on.
    std::map<std::string, double> lost_answer;
    // Optional: the disconnect at teardown, for a backend whose disconnect waits on the task clock (the CGX
    // continuity checkpoint); empty means set_connected(false) on the test thread.
    std::function<void()> disconnect;

    SnapshotRig() = default;
    SnapshotRig(const SnapshotRig&) = delete;
    SnapshotRig& operator=(const SnapshotRig&) = delete;
    ~SnapshotRig() {
        if (!driver) return;
        try {
            if (disconnect)
                disconnect();
            else
                driver->set_connected(false);
        } catch (...) {
        }
    }

    // Moves the task clock and lets the woken poll body finish its tick.
    void pass(snap_chrono::seconds d) {
        clock->advance(d);
        (void)clock->wait_for_woken_settled(kSnapshotBound);
        (void)clock->wait_for_waiters(1, snap_chrono::milliseconds(300));  // parked again, unless the poll body ended
    }
    // The connect's poll body parks on the clock after Connect returns.
    void await_poll() { (void)clock->wait_for_waiters(1, snap_chrono::milliseconds(2000)); }
};

struct SnapshotGetter {
    std::string name;
    std::function<double(AlpacaDriver&)> read;
};

// Every served value as a number: a position, a flag, a pier side.
template <class T>
double snap_text(const T& v) {
    return static_cast<double>(v);
}

// A dead-reckoning mount (Sky-Watcher, decision 0010 Sky-Watcher adoption point 2) advances its position with the
// clock between two reads, so a value is compared within this margin; a refused getter throws, and a dropped or
// zeroed frame is far outside it.
constexpr double kSnapshotValueMargin = 0.01;

[[maybe_unused]] std::vector<SnapshotGetter> snapshot_telescope_getters(bool with_slewing) {
    using alpacacore::TelescopeDriver;
    std::vector<SnapshotGetter> g;
#define SNAP_TEL(label, call) \
    g.push_back({label, [](AlpacaDriver& d) { return snap_text(static_cast<TelescopeDriver&>(d).call); }});
    SNAP_TEL("RightAscension", get_right_ascension())
    SNAP_TEL("Declination", get_declination())
    SNAP_TEL("Altitude", get_altitude())
    SNAP_TEL("Azimuth", get_azimuth())
    SNAP_TEL("SideOfPier", get_side_of_pier())
    SNAP_TEL("Tracking", get_tracking())
    if (with_slewing) SNAP_TEL("Slewing", get_slewing())
#undef SNAP_TEL
    return g;
}

// The Celestron focus motor has no temperature sensor (its Temperature getter throws NotImplemented, not served
// from the frame), so its list leaves Temperature out.
[[maybe_unused]] std::vector<SnapshotGetter> snapshot_focuser_getters(bool with_temperature = true) {
    using alpacacore::FocuserDriver;
    std::vector<SnapshotGetter> g;
#define SNAP_FOC(label, call) \
    g.push_back({label, [](AlpacaDriver& d) { return snap_text(static_cast<FocuserDriver&>(d).call); }});
    SNAP_FOC("Position", get_position())
    SNAP_FOC("IsMoving", get_is_moving())
    if (with_temperature) SNAP_FOC("Temperature", get_temperature())
#undef SNAP_FOC
    return g;
}

[[maybe_unused]] std::vector<SnapshotGetter> snapshot_rotator_getters() {
    using alpacacore::RotatorDriver;
    std::vector<SnapshotGetter> g;
#define SNAP_ROT(label, call) \
    g.push_back({label, [](AlpacaDriver& d) { return snap_text(static_cast<RotatorDriver&>(d).call); }});
    SNAP_ROT("Position", get_position())
    SNAP_ROT("MechanicalPosition", get_mechanical_position())
    SNAP_ROT("IsMoving", get_is_moving())
#undef SNAP_ROT
    return g;
}

[[maybe_unused]] std::vector<SnapshotGetter> snapshot_dome_getters() {
    using alpacacore::DomeDriver;
    std::vector<SnapshotGetter> g;
#define SNAP_DOME(label, call) \
    g.push_back({label, [](AlpacaDriver& d) { return snap_text(static_cast<DomeDriver&>(d).call); }});
    SNAP_DOME("Azimuth", get_azimuth())
    SNAP_DOME("Altitude", get_altitude())
    SNAP_DOME("Slewing", get_slewing())
    SNAP_DOME("ShutterStatus", get_shutter_status())
    SNAP_DOME("AtPark", get_at_park())
    SNAP_DOME("Slaved", get_slaved())
#undef SNAP_DOME
    return g;
}

[[maybe_unused]] std::vector<SnapshotGetter> snapshot_covercalibrator_getters() {
    using alpacacore::CoverCalibratorDriver;
    std::vector<SnapshotGetter> g;
#define SNAP_CC(label, call) \
    g.push_back({label, [](AlpacaDriver& d) { return snap_text(static_cast<CoverCalibratorDriver&>(d).call); }});
    SNAP_CC("CoverState", get_cover_state())
    SNAP_CC("CoverMoving", get_cover_moving())
    SNAP_CC("CalibratorState", get_calibrator_state())
    SNAP_CC("CalibratorChanging", get_calibrator_changing())
    SNAP_CC("Brightness", get_brightness())
#undef SNAP_CC
    return g;
}

// The first two switches of the fake (a switch and an analog output); MaxSwitch is served from the connect's slots.
[[maybe_unused]] std::vector<SnapshotGetter> snapshot_switch_getters() {
    using alpacacore::SwitchDriver;
    std::vector<SnapshotGetter> g;
#define SNAP_SW(label, call) \
    g.push_back({label, [](AlpacaDriver& d) { return snap_text(static_cast<SwitchDriver&>(d).call); }});
    SNAP_SW("GetSwitchValue0", get_switch_value(0))
    SNAP_SW("GetSwitchValue1", get_switch_value(1))
    SNAP_SW("GetSwitch1", get_switch(1))
#undef SNAP_SW
    return g;
}

// IsSafe, the one SafetyMonitor member (the remotealpaca and Jackery rigs).
[[maybe_unused]] std::vector<SnapshotGetter> snapshot_safetymonitor_getters() {
    return {{"IsSafe", [](AlpacaDriver& d) {
                 return snap_text(static_cast<alpacacore::SafetyMonitorDriver&>(d).get_is_safe());
             }}};
}

bool snapshot_has_time_stamp(const AlpacaDriver& driver) {
    const auto state = driver.get_device_state();
    return std::any_of(state.begin(), state.end(), [](const auto& e) { return e.name == "TimeStamp"; });
}

#ifdef ALPACACORE_ENABLE_SKYWATCHER
// Poll pause seam of the Sky-Watcher driver; the connect recipe of test_skywatcher_snapshot.cpp.
std::unique_ptr<SnapshotRig> snapshot_rig_skywatcher_telescope() {
    namespace sw = alpacacore::vendor::skywatcher;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto mount = std::make_shared<alpacacore::test::FakeSkyWatcherMount>();
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.udp_port = mount->port();
    info.response_timeout_ms = 250;
    rig.fake = mount;
    rig.driver = sw::create_skywatcher_telescope(0, info, -33.856784, 151.215297, 42.0, {}, {}, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    auto* driver = rig.driver.get();
    rig.hold_frame = [driver] {
        sw::set_status_poll_paused_for_testing(static_cast<alpacacore::TelescopeDriver&>(*driver), true);
    };
    rig.lose_link = [driver, mount] {
        mount->set_silent(true);
        sw::set_status_poll_paused_for_testing(static_cast<alpacacore::TelescopeDriver&>(*driver), false);
    };
    return rig_owner;
}
#endif

#ifdef ALPACACORE_ENABLE_BISQUE
// Recipe of test_bisque_telescope_snapshot.cpp (Rig): paused poll, one direct tick for the loss.
// Slewing is control-path state there (decision 0010, Bisque adoption), so it is not swept.
std::unique_ptr<SnapshotRig> snapshot_rig_bisque_telescope() {
    namespace bq = alpacacore::vendor::bisque;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto mount = std::make_shared<alpacacore::test::FakeBisqueMount>();
    auto server = std::make_shared<alpacacore::test::FakeMountServer>(mount->responder());
    REQUIRE(server->ok());
    bq::ConnectionInfo info;
    info.host = "127.0.0.1";
    info.tcp_port = server->port();
    info.response_timeout_ms = 300;
    rig.fake = std::make_shared<std::pair<decltype(mount), decltype(server)>>(mount, server);
    rig.driver = bq::create_bisque_telescope(0, info, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    auto* driver = rig.driver.get();
    rig.hold_frame = [driver] {
        bq::set_status_poll_paused_for_testing(static_cast<alpacacore::TelescopeDriver&>(*driver), true);
    };
    rig.lose_link = [driver, mount] {
        mount->mute = true;
        bq::set_status_poll_paused_for_testing(static_cast<alpacacore::TelescopeDriver&>(*driver), false);
    };
    rig.tick = [driver] { bq::poll_status_now_for_testing(static_cast<alpacacore::TelescopeDriver&>(*driver)); };
    rig.left_out = {"Slewing"};
    return rig_owner;
}
#endif

#ifdef ALPACACORE_ENABLE_SYNSCAN
struct SnapshotHandset {
    std::atomic<bool> mute{false};
};

// The handset answers of test_synscan_telescope_snapshot.cpp (reply()), an EQ mount idle on a fixed position.
std::string snapshot_synscan_reply(SnapshotHandset& st, const std::string& chunk) {
    if (chunk.empty()) return "0#";
    if (st.mute.load() && chunk[0] != 'K' && chunk[0] != 'V') return "";
    switch (chunk[0]) {
        case 'K':
            return std::string(1, chunk.size() > 1 ? chunk[1] : 'K') + "#";
        case 'V':
            return "042A00#";
        case 'e':
            return "5CECE200,D001B900#";
        case 'z':
            return "8A4FDA00,0D527400#";
        case 'L':
            return "0#";
        case 'm':
            return std::string(1, '\x32') + "#";
        case 'p':
            return "E#";
        case 't':
            return std::string(1, '\x01') + "#";
        default:
            return "#";
    }
}

std::unique_ptr<SnapshotRig> snapshot_rig_synscan_telescope() {
    namespace sc = alpacacore::vendor::synscan;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto st = std::make_shared<SnapshotHandset>();
    auto server = std::make_shared<alpacacore::test::FakeMountServer>(
        [st](const std::string& c) { return snapshot_synscan_reply(*st, c); });
    REQUIRE(server->ok());
    sc::ConnectionInfo info;
    info.type = sc::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = server->port();
    info.response_timeout_ms = 300;
    rig.fake = std::make_shared<std::pair<decltype(st), decltype(server)>>(st, server);
    rig.driver = sc::create_synscan_telescope_with_site(0, info, sc::SynScanVersion::V4, -33.856784, 151.215297, 42.0,
                                                        false, sc::SynScanAlignmentSetting::Auto, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    auto* driver = rig.driver.get();
    rig.hold_frame = [driver] {
        sc::set_status_poll_paused_for_testing(static_cast<alpacacore::TelescopeDriver&>(*driver), true);
    };
    rig.lose_link = [driver, st] {
        st->mute = true;
        sc::set_status_poll_paused_for_testing(static_cast<alpacacore::TelescopeDriver&>(*driver), false);
    };
    rig.tick = [driver] { sc::poll_status_now_for_testing(static_cast<alpacacore::TelescopeDriver&>(*driver)); };
    return rig_owner;
}
#endif

#ifdef ALPACACORE_ENABLE_IOPTRON
// Recipe of test_ioptron_polled_state.cpp (make_tcp_rig): no site and no time sync on connect, so the poll is the
// only reader the clock wakes; the loss is a mount whose reads fail, with the poll running on.
std::unique_ptr<SnapshotRig> snapshot_rig_ioptron_telescope() {
    namespace iop = alpacacore::vendor::ioptron;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto mount = std::make_shared<alpacacore::test::FakeIoptronMount>("0012", 12.0);
    REQUIRE(mount->ok());
    mount->set_alt_az(45.0, 180.0);
    iop::ConnectionInfo info;
    info.type = iop::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = mount->port();
    rig.fake = mount;
    rig.driver =
        iop::create_ioptron_telescope_with_site(0, info, std::nullopt, std::nullopt, std::nullopt, false, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    auto* driver = rig.driver.get();
    rig.hold_frame = [driver] {
        iop::set_state_poll_paused_for_testing(static_cast<alpacacore::TelescopeDriver&>(*driver), true);
    };
    rig.lose_link = [driver, mount] {
        mount->set_fail_reads(true);
        iop::set_state_poll_paused_for_testing(static_cast<alpacacore::TelescopeDriver&>(*driver), false);
    };
    rig.tick = [driver] { iop::poll_state_now_for_testing(static_cast<alpacacore::TelescopeDriver&>(*driver)); };
    return rig_owner;
}
#endif

#ifdef ALPACACORE_ENABLE_ONSTEP
// Recipe of onstep_telescope_rig.h (Rig): paused poll, one direct tick for the loss.
std::unique_ptr<SnapshotRig> snapshot_rig_onstep_telescope() {
    namespace ons = alpacacore::vendor::onstep;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto mount = sweep_onstepx("NpEW180#");  // tracking, no GOTO, not parked
    auto server = std::make_shared<alpacacore::test::FakeMountServer>(alpacacore::test::onstep_responder(mount));
    REQUIRE(server->ok());
    ons::ConnectionInfo info;
    info.type = ons::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = server->port();
    info.response_timeout_ms = 300;
    rig.fake = server;
    rig.driver = ons::create_onstep_telescope_with_site(0, info, -33.856784, 151.215297, 42.0, false, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    auto* driver = rig.driver.get();
    rig.hold_frame = [driver] {
        ons::set_status_poll_paused_for_testing(static_cast<alpacacore::TelescopeDriver&>(*driver), true);
    };
    rig.lose_link = [driver, mount] {
        mount->mute = true;
        ons::set_status_poll_paused_for_testing(static_cast<alpacacore::TelescopeDriver&>(*driver), false);
    };
    rig.tick = [driver] { ons::poll_status_now_for_testing(static_cast<alpacacore::TelescopeDriver&>(*driver)); };
    return rig_owner;
}

// The OnStepX focuser over the tier-2 fake (test_onstep_focuser.cpp): a silent controller holds the frame. For the loss
// it answers garbage (kOnStepGarbledReply), and the poll on the rig's clock runs on into the loss.
std::unique_ptr<SnapshotRig> snapshot_rig_onstep_focuser() {
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto fake = std::make_shared<OnStepFocuserFake>();
    Hosted hosted = onstep_focuser_hosted(false, *rig.clock, fake);
    rig.fake = hosted.fake;
    rig.driver = std::move(hosted.driver);
    rig.driver->set_connected(true);
    rig.await_poll();
    rig.hold_frame = [fake] { fake->silent->store(true); };
    rig.lose_link = [fake] { fake->garbled->store(true); };
    return rig_owner;
}

// The OnStepX switch over the tier-2 fake (test_onstep_switch.cpp): a silent controller holds the frame. For the loss
// it answers garbage (kOnStepGarbledReply), and the poll on the rig's clock runs on into the loss.
std::unique_ptr<SnapshotRig> snapshot_rig_onstep_switch() {
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto fake = std::make_shared<OnStepSwitchFake>();
    Hosted hosted = onstep_switch_hosted(false, *rig.clock, fake);
    rig.fake = hosted.fake;
    rig.driver = std::move(hosted.driver);
    rig.driver->set_connected(true);
    rig.await_poll();
    rig.hold_frame = [fake] { fake->silent->store(true); };
    rig.lose_link = [fake] { fake->garbled->store(true); };
    return rig_owner;
}

// The OnStepX rotator over the tier-2 fake (test_onstep_rotator.cpp): a silent controller holds the frame. For the loss
// it answers garbage (kOnStepGarbledReply), and the poll on the rig's clock runs on into the loss.
std::unique_ptr<SnapshotRig> snapshot_rig_onstep_rotator() {
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto fake = std::make_shared<OnStepRotatorFake>();
    Hosted hosted = onstep_rotator_hosted(false, *rig.clock, fake);
    rig.fake = hosted.fake;
    rig.driver = std::move(hosted.driver);
    rig.driver->set_connected(true);
    rig.await_poll();
    rig.hold_frame = [fake] { fake->silent->store(true); };
    rig.lose_link = [fake] { fake->garbled->store(true); };
    return rig_owner;
}
#endif

#ifdef ALPACACORE_ENABLE_CELESTRON
struct SnapshotNexStar {
    std::atomic<bool> mute{false};
};

// The mount answers of test_celestron_telescope.cpp (snapshot_reply()): a German equatorial idle, tracking on.
std::string snapshot_celestron_reply(SnapshotNexStar& st, const std::string& chunk) {
    if (chunk.empty()) return "0#";
    if (st.mute.load()) return "";
    switch (chunk[0]) {
        case 'K':  // echo: the check after a reply timeout (#3710)
            return chunk.substr(1, 1) + "#";
        case 'm':
            return std::string(1, static_cast<char>(24)) + "#";
        case 'V':
            return std::string("\x05\x23#", 3);
        case 'w':
            return std::string(8, '\0') + "#";
        case 'e':
        case 'E':
            return "12AB0500,20000500#";
        case 'z':
        case 'Z':
            return "20AB0500,10000500#";
        case 'L':
            return "0#";
        case 'J':
            return "1#";
        case 'p':
            return "W#";
        case 't':
            return std::string("\x02#");
        case 'P': {
            const unsigned char op = chunk.size() > 3 ? static_cast<unsigned char>(chunk[3]) : 0;
            const unsigned char device = chunk.size() > 2 ? static_cast<unsigned char>(chunk[2]) : 0;
            if (op == 0xFE && device == 0x32) return std::string("\x01\x00#", 3);
            if (op == 0xFE) return std::string("\x00\x00#", 3);
            if (op == 0x26) return "#";
            return std::string("\xFF#");
        }
        default:
            return "#";
    }
}

std::unique_ptr<SnapshotRig> snapshot_rig_celestron_telescope() {
    namespace cel = alpacacore::vendor::celestron;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto st = std::make_shared<SnapshotNexStar>();
    auto server = std::make_shared<alpacacore::test::FakeMountServer>(
        [st](const std::string& c) { return snapshot_celestron_reply(*st, c); });
    REQUIRE(server->ok());
    cel::ConnectionInfo info;
    info.type = cel::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = server->port();
    info.response_timeout_ms = 300;
    rig.fake = std::make_shared<std::pair<decltype(st), decltype(server)>>(st, server);
    rig.driver = cel::create_celestron_telescope_with_site(0, info, -33.856784, 151.215297, 42.0, false,
                                                           cel::CelestronAlignmentSetting::Auto, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    auto* driver = rig.driver.get();
    rig.hold_frame = [driver] {
        cel::set_status_poll_paused_for_testing(static_cast<alpacacore::TelescopeDriver&>(*driver), true);
    };
    rig.lose_link = [driver, st] {
        st->mute = true;
        cel::set_status_poll_paused_for_testing(static_cast<alpacacore::TelescopeDriver&>(*driver), false);
    };
    rig.tick = [driver] { cel::poll_status_now_for_testing(static_cast<alpacacore::TelescopeDriver&>(*driver)); };
    return rig_owner;
}

// Recipe of test_celestron_cgx_link_loss.cpp: the AUX fake over a pty, a paused poll to hold the frame. The
// coordinate getters need a reference, so the hook runs FindHome (the fake completes it at once, no clock wait), and
// the disconnect's continuity checkpoint sleeps on the task clock, so teardown drains it (cgx_clock_cleanup.h).
std::unique_ptr<SnapshotRig> snapshot_rig_celestron_cgx_telescope() {
    namespace cel = alpacacore::vendor::celestron;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto fake = std::make_shared<alpacacore::test::FakeCelestronCgxMount>();
    REQUIRE(fake->ok());
    fake->set_auto_complete_motions(true);
    rig.fake = fake;
    cel::CelestronCgxConnectionInfo info;
    info.port_path = fake->slave_path();
    info.site_latitude_degrees = 45.0;
    info.site_longitude_degrees = -75.0;
    rig.driver = cel::create_celestron_cgx_telescope(0, info, *rig.clock);
    auto* driver = static_cast<alpacacore::TelescopeDriver*>(rig.driver.get());
    driver->set_connected(true);
    rig.await_poll();
    driver->find_home();
    const auto deadline = snap_chrono::steady_clock::now() + kSnapshotBound;
    while (driver->get_slewing() && snap_chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(snap_chrono::milliseconds(1));
    REQUIRE(driver->get_at_home());
    rig.hold_frame = [driver] { cel::set_state_poll_paused_for_testing(*driver, true); };
    rig.lose_link = [driver, fake] {
        fake->set_muted(true);
        cel::set_state_poll_paused_for_testing(*driver, false);
    };
    rig.tick = [driver] { cel::poll_state_now_for_testing(*driver); };
    rig.disconnect = [driver, clock = rig.clock] { alpacacore::test::set_cgx_connected(*driver, *clock, false); };
    return rig_owner;
}

// Recipe of test_celestron_focuser.cpp: the AUX fake over a pty, muted to hold the frame.
std::unique_ptr<SnapshotRig> snapshot_rig_celestron_focuser() {
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto fake = std::make_shared<alpacacore::test::FakeCelestronFocuser>();
    rig.fake = fake;
    rig.driver = alpacacore::vendor::celestron::create_celestron_focuser(0, fake->slave_path(), *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    rig.hold_frame = [fake] { fake->set_muted(true); };
    return rig_owner;
}

// Recipe of test_celestron_dew_heater_switch.cpp: the AUX fake over a pty. Its poll answers are frozen from the
// start (hold_values), and muting it holds the frame: the one poll the clock step wakes fails, under the latch.
std::unique_ptr<SnapshotRig> snapshot_rig_celestron_switch() {
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto fake = std::make_shared<alpacacore::test::FakeCelestronDewHeater>();
    fake->hold_values(true);
    rig.fake = fake;
    rig.driver = alpacacore::vendor::celestron::create_celestron_dew_heater_switch(0, fake->slave_path(), *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    rig.hold_frame = [fake] { fake->set_muted(true); };
    return rig_owner;
}
#endif

#ifdef ALPACACORE_ENABLE_GEMINI
// Recipe of test_gemini_focuser_snapshot.cpp. The fake has no mute: its garbage state replies fail a poll at
// once, without the serial timeout.
std::unique_ptr<SnapshotRig> snapshot_rig_gemini_focuser() {
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto fake = std::make_shared<alpacacore::test::FakeGeminiFocuser>();
    rig.fake = fake;
    rig.driver = alpacacore::vendor::gemini::create_gemini_focuser(0, fake->slave_path(), 9600, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    rig.hold_frame = [fake] { fake->set_garbage_state_replies(true); };
    return rig_owner;
}
#endif

#ifdef ALPACACORE_ENABLE_QHY
// Recipe of test_qhy_focuser_snapshot.cpp.
std::unique_ptr<SnapshotRig> snapshot_rig_qhy_focuser() {
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto fake = std::make_shared<alpacacore::test::FakeQhyQFocuser>();
    rig.fake = fake;
    rig.driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake->slave_path(), {}, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    rig.hold_frame = [fake] { fake->set_muted(true); };
    return rig_owner;
}
#endif

#ifdef ALPACACORE_ENABLE_SVBONY_FOCUSER
std::unique_ptr<SnapshotRig> snapshot_rig_svbony_focuser() {
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto fake = std::make_shared<alpacacore::test::FakeSvbonySv242>();
    rig.fake = fake;
    rig.driver = alpacacore::vendor::svbony::create_svbony_sv242_focuser(0, fake->slave_path(), *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    rig.hold_frame = [fake] { fake->set_muted(true); };
    return rig_owner;
}
#endif

#ifdef ALPACACORE_ENABLE_PEGASUSASTRO
// Recipe of test_pegasusastro_rotator.cpp: a muted unit holds the frame (each poll waits out its reply timeout).
std::unique_ptr<SnapshotRig> snapshot_rig_pegasusastro_rotator() {
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto fake = std::make_shared<alpacacore::test::FakePegasusFalcon>();
    rig.fake = fake;
    rig.driver = alpacacore::vendor::pegasusastro::create_pegasusastro_rotator(0, fake->slave_path(), *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    rig.hold_frame = [fake] { fake->set_muted(true); };
    return rig_owner;
}
#endif

#ifdef ALPACACORE_ENABLE_ALNITAK
// Recipe of test_alnitak_covercalibrator.cpp: a muted panel holds the frame (each poll waits out its reply timeout).
std::unique_ptr<SnapshotRig> snapshot_rig_alnitak_covercalibrator() {
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto fake = std::make_shared<alpacacore::test::FakeAlnitakFlatPanel>();
    rig.fake = fake;
    rig.driver = alpacacore::vendor::alnitak::create_alnitak_covercalibrator(0, fake->slave_path(), *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    rig.hold_frame = [fake] { fake->set_muted(true); };
    return rig_owner;
}
#endif
#ifdef ALPACACORE_ENABLE_DEEPSKYDAD
// Recipe of test_deepskydad_covercalibrator.cpp: a muted panel holds the frame (each poll waits out its reply timeout).
std::unique_ptr<SnapshotRig> snapshot_rig_deepskydad_covercalibrator() {
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto fake = std::make_shared<alpacacore::test::FakeDeepSkyDadFlatPanel>();
    rig.fake = fake;
    rig.driver = alpacacore::vendor::deepskydad::create_deepskydad_covercalibrator(0, fake->slave_path(), *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    rig.hold_frame = [fake] { fake->set_muted(true); };
    return rig_owner;
}
#endif

#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
// Recipe of test_primalucelab_alto.cpp: a silent ALTO holds the frame (each poll waits out its reply timeout; one
// failed poll stays under the driver's three-poll fault threshold).
std::unique_ptr<SnapshotRig> snapshot_rig_primalucelab_covercalibrator() {
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto fake = std::make_shared<alpacacore::test::FakePrimaLuceAlto>();
    rig.fake = fake;
    rig.driver = alpacacore::vendor::primalucelab::create_primalucelab_alto(0, fake->slave_path(), *rig.clock);
    rig.driver->set_connected(true);
    // The ALTO's MODNAME/SN/SWVERS handshake runs before the poll parks: the same 5 s bound as its own test rig.
    (void)rig.clock->wait_for_waiters(1, snap_chrono::milliseconds(5000));
    rig.hold_frame = [fake] { fake->set_silent(true); };
    // The ALTO has no calibrator: Brightness is PropertyNotImplemented on a live link, so it has no frame to serve.
    // CalibratorState (NotPresent) and CalibratorChanging (false) are static but still sit behind the connection
    // check, so they stay in the sweep and must refuse once the link is lost.
    rig.left_out = {"Brightness"};
    return rig_owner;
}

// Recipe of test_primalucelab_giotto.cpp: a silent GIOTTO holds the frame, as the ALTO above. Brightness and
// CalibratorState come from the frame; the cover is NotPresent behind the connection check.
std::unique_ptr<SnapshotRig> snapshot_rig_primalucelab_covercalibrator_giotto() {
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto fake = std::make_shared<alpacacore::test::FakePrimaLuceGiotto>();
    rig.fake = fake;
    rig.driver = alpacacore::vendor::primalucelab::create_primalucelab_giotto(0, fake->slave_path(), *rig.clock);
    rig.driver->set_connected(true);
    // The GIOTTO's MODNAME/MAX_BRIGHTNESS/SWVERS/SN handshake runs before the poll parks: the same 5 s bound.
    (void)rig.clock->wait_for_waiters(1, snap_chrono::milliseconds(5000));
    rig.hold_frame = [fake] { fake->set_silent(true); };
    return rig_owner;
}
#endif

#ifdef ALPACACORE_ENABLE_ASTROASIS
// Recipe of test_astroasis_focuser.cpp: the HID fake with its reads timing out ("dead") holds the frame.
std::unique_ptr<SnapshotRig> snapshot_rig_astroasis_focuser() {
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto state = std::make_shared<alpacacore::test::FakeHidState>();
    rig.fake = state;
    rig.driver = alpacacore::vendor::astroasis::create_astroasis_focuser(
        0, "/dev/hidraw-fake",
        std::make_unique<alpacacore::test::LockedAstroasisHidTransport>(
            std::make_unique<alpacacore::test::FakeHidTransport>(state)),
        *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    rig.hold_frame = [state] {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->dead = true;
    };
    return rig_owner;
}
#endif

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
// Recipe of test_remotealpaca_observingconditions.cpp: the scripted upstream behind FakeHttpClient, a 1 s poll (the
// 1 to 60 s range's least, so the sweep's one-second steps are polls). The poll pause seam holds the frame; the loss
// is the upstream timing out (a refusal would be a loss at once), so the latch and the bound decide it.
std::unique_ptr<SnapshotRig> snapshot_rig_remotealpaca_observingconditions() {
    namespace remote = alpacacore::vendor::remotealpaca;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto upstream = std::make_shared<RemoteUpstreamFake>();
    rig.fake = upstream;
    remote::RemoteObservingConditionsConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    config.poll_period = snap_chrono::seconds(1);
    rig.driver = remote::create_remotealpaca_observingconditions(0, config, upstream->http.client(), {}, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    auto* driver = static_cast<alpacacore::ObservingConditionsDriver*>(rig.driver.get());
    rig.hold_frame = [driver] { remote::set_poll_paused_for_testing(*driver, true); };
    rig.lose_link = [driver, upstream] {
        upstream->http.fail_next(1000);
        remote::set_poll_paused_for_testing(*driver, false);
    };
    return rig_owner;
}

// As the observing conditions rig, over a SafetyMonitor upstream that reads safe.
std::unique_ptr<SnapshotRig> snapshot_rig_remotealpaca_safetymonitor() {
    namespace remote = alpacacore::vendor::remotealpaca;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto upstream = std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::SafetyMonitor);
    rig.fake = upstream;
    remote::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    config.poll_period = snap_chrono::seconds(1);
    rig.driver = remote::create_remotealpaca_safetymonitor(0, config, upstream->http.client(), {}, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    auto* driver = static_cast<alpacacore::SafetyMonitorDriver*>(rig.driver.get());
    rig.hold_frame = [driver] { remote::set_poll_paused_for_testing(*driver, true); };
    rig.lose_link = [driver, upstream] {
        upstream->http.fail_next(1000);
        remote::set_poll_paused_for_testing(*driver, false);
    };
    // Decision 0009 rule 3: a lost link never reads safe, and IsSafe does not throw (#1753).
    rig.lost_answer = {{"IsSafe", 0.0}};
    return rig_owner;
}

// As the observing conditions rig, over a Rotator upstream that is not moving.
std::unique_ptr<SnapshotRig> snapshot_rig_remotealpaca_rotator() {
    namespace remote = alpacacore::vendor::remotealpaca;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto upstream = std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::Rotator);
    rig.fake = upstream;
    remote::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    config.poll_period = snap_chrono::seconds(1);
    rig.driver = remote::create_remotealpaca_rotator(0, config, upstream->http.client(), {}, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    auto* driver = static_cast<alpacacore::RotatorDriver*>(rig.driver.get());
    rig.hold_frame = [driver] { remote::set_poll_paused_for_testing(*driver, true); };
    rig.lose_link = [driver, upstream] {
        upstream->http.fail_next(1000);
        remote::set_poll_paused_for_testing(*driver, false);
    };
    return rig_owner;
}

// As the observing conditions rig, over a FilterWheel upstream at rest on slot 0.
std::unique_ptr<SnapshotRig> snapshot_rig_remotealpaca_filterwheel() {
    namespace remote = alpacacore::vendor::remotealpaca;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto upstream = std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::FilterWheel);
    rig.fake = upstream;
    remote::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    config.poll_period = snap_chrono::seconds(1);
    rig.driver = remote::create_remotealpaca_filterwheel(0, config, upstream->http.client(), {}, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    auto* driver = static_cast<alpacacore::FilterWheelDriver*>(rig.driver.get());
    rig.hold_frame = [driver] { remote::set_poll_paused_for_testing(*driver, true); };
    rig.lose_link = [driver, upstream] {
        upstream->http.fail_next(1000);
        remote::set_poll_paused_for_testing(*driver, false);
    };
    return rig_owner;
}

// As the rotator rig, over a Telescope upstream that is tracking and not slewing.
std::unique_ptr<SnapshotRig> snapshot_rig_remotealpaca_telescope() {
    namespace remote = alpacacore::vendor::remotealpaca;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto upstream = std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::Telescope);
    rig.fake = upstream;
    remote::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    config.poll_period = snap_chrono::seconds(1);
    rig.driver = remote::create_remotealpaca_telescope(0, config, upstream->http.client(), {}, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    auto* driver = static_cast<alpacacore::TelescopeDriver*>(rig.driver.get());
    rig.hold_frame = [driver] { remote::set_poll_paused_for_testing(*driver, true); };
    rig.lose_link = [driver, upstream] {
        upstream->http.fail_next(1000);
        remote::set_poll_paused_for_testing(*driver, false);
    };
    return rig_owner;
}

// As the observing conditions rig, over a Focuser upstream that is not moving.
std::unique_ptr<SnapshotRig> snapshot_rig_remotealpaca_focuser() {
    namespace remote = alpacacore::vendor::remotealpaca;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto upstream = std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::Focuser);
    rig.fake = upstream;
    remote::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    config.poll_period = snap_chrono::seconds(1);
    rig.driver = remote::create_remotealpaca_focuser(0, config, upstream->http.client(), {}, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    auto* driver = static_cast<alpacacore::FocuserDriver*>(rig.driver.get());
    rig.hold_frame = [driver] { remote::set_poll_paused_for_testing(*driver, true); };
    rig.lose_link = [driver, upstream] {
        upstream->http.fail_next(1000);
        remote::set_poll_paused_for_testing(*driver, false);
    };
    return rig_owner;
}

[[maybe_unused]] std::vector<SnapshotGetter> snapshot_filterwheel_getters() {
    return {{"Position",
             [](AlpacaDriver& d) { return snap_text(static_cast<alpacacore::FilterWheelDriver&>(d).get_position()); }}};
}

// As the observing conditions rig, over a Switch upstream (switch 0 on, switch 1 at 40); MaxSwitch is served from what
// the Connect read.
std::unique_ptr<SnapshotRig> snapshot_rig_remotealpaca_switch() {
    namespace remote = alpacacore::vendor::remotealpaca;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto upstream = std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::Switch);
    rig.fake = upstream;
    remote::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    config.poll_period = snap_chrono::seconds(1);
    rig.driver = remote::create_remotealpaca_switch(0, config, upstream->http.client(), {}, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    auto* driver = static_cast<alpacacore::SwitchDriver*>(rig.driver.get());
    rig.hold_frame = [driver] { remote::set_poll_paused_for_testing(*driver, true); };
    rig.lose_link = [driver, upstream] {
        upstream->http.fail_next(1000);
        remote::set_poll_paused_for_testing(*driver, false);
    };
    return rig_owner;
}

// As the rotator rig, over a Camera upstream that is not exposing.
std::unique_ptr<SnapshotRig> snapshot_rig_remotealpaca_camera() {
    namespace remote = alpacacore::vendor::remotealpaca;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto upstream = std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::Camera);
    rig.fake = upstream;
    remote::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    config.poll_period = snap_chrono::seconds(1);
    rig.driver = remote::create_remotealpaca_camera(0, config, upstream->http.client(), {}, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    auto* driver = static_cast<alpacacore::CameraDriver*>(rig.driver.get());
    rig.hold_frame = [driver] { remote::set_poll_paused_for_testing(*driver, true); };
    rig.lose_link = [driver, upstream] {
        upstream->http.fail_next(1000);
        remote::set_poll_paused_for_testing(*driver, false);
    };
    return rig_owner;
}

// The camera members a poll measures: CameraState, ImageReady and the cooler's CCDTemperature and CoolerPower.
[[maybe_unused]] std::vector<SnapshotGetter> snapshot_camera_getters() {
    using alpacacore::CameraDriver;
    std::vector<SnapshotGetter> g;
#define SNAP_CAM(label, call) \
    g.push_back({label, [](AlpacaDriver& d) { return snap_text(static_cast<CameraDriver&>(d).call); }});
    SNAP_CAM("CameraState", get_camera_state())
    SNAP_CAM("ImageReady", get_image_ready())
    SNAP_CAM("CCDTemperature", get_ccd_temperature())
    SNAP_CAM("CoolerPower", get_cooler_power())
#undef SNAP_CAM
    return g;
}

// As the rotator rig, over a Dome upstream that is not slewing.
std::unique_ptr<SnapshotRig> snapshot_rig_remotealpaca_dome() {
    namespace remote = alpacacore::vendor::remotealpaca;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto upstream = std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::Dome);
    rig.fake = upstream;
    remote::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    config.poll_period = snap_chrono::seconds(1);
    rig.driver = remote::create_remotealpaca_dome(0, config, upstream->http.client(), {}, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    auto* driver = static_cast<alpacacore::DomeDriver*>(rig.driver.get());
    rig.hold_frame = [driver] { remote::set_poll_paused_for_testing(*driver, true); };
    rig.lose_link = [driver, upstream] {
        upstream->http.fail_next(1000);
        remote::set_poll_paused_for_testing(*driver, false);
    };
    return rig_owner;
}

// As the rotator rig, over a CoverCalibrator upstream with its cover Closed and its calibrator Off.
std::unique_ptr<SnapshotRig> snapshot_rig_remotealpaca_covercalibrator() {
    namespace remote = alpacacore::vendor::remotealpaca;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto upstream = std::make_shared<RemoteUpstreamFake>(alpacacore::test::AlpacaUpstreamScript::Kind::CoverCalibrator);
    rig.fake = upstream;
    remote::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    config.poll_period = snap_chrono::seconds(1);
    rig.driver = remote::create_remotealpaca_covercalibrator(0, config, upstream->http.client(), {}, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    auto* driver = static_cast<alpacacore::CoverCalibratorDriver*>(rig.driver.get());
    rig.hold_frame = [driver] { remote::set_poll_paused_for_testing(*driver, true); };
    rig.lose_link = [driver, upstream] {
        upstream->http.fail_next(1000);
        remote::set_poll_paused_for_testing(*driver, false);
    };
    return rig_owner;
}

[[maybe_unused]] std::vector<SnapshotGetter> snapshot_observingconditions_getters() {
    using alpacacore::ObservingConditionsDriver;
    std::vector<SnapshotGetter> g;
#define SNAP_OC(label, call) \
    g.push_back({label, [](AlpacaDriver& d) { return snap_text(static_cast<ObservingConditionsDriver&>(d).call); }});
    SNAP_OC("Temperature", get_temperature())
    SNAP_OC("Humidity", get_humidity())
    SNAP_OC("Pressure", get_pressure())
    SNAP_OC("AveragePeriod", get_average_period())
#undef SNAP_OC
    return g;
}
#endif

#ifdef ALPACACORE_ENABLE_ZWO
std::unique_ptr<SnapshotRig> snapshot_rig_zwo_telescope() {
    namespace zwo = alpacacore::vendor::zwo;
    auto rig = std::make_unique<SnapshotRig>();
    auto muted = std::make_shared<std::atomic<bool>>(false);
    auto mount =
        std::make_shared<alpacacore::test::FakeMountServer>([muted](const std::string& command) -> std::string {
            if (command.find(":GVP#") != std::string::npos) return "AM5#";
            if (command.find(":GMA#") != std::string::npos) return "012345ABCDEF#";
            if (command.find(":GU#") != std::string::npos) return muted->load() ? "e1#" : "NG#";
            if (command.find(":GR#") != std::string::npos) return "12:00:00#";
            if (command.find(":GD#") != std::string::npos) return "+45*00:00#";
            if (command.find(":GA#") != std::string::npos) return "+45*00:00#";
            if (command.find(":GZ#") != std::string::npos) return "180*00:00#";
            if (command.find(":Ggr#") != std::string::npos) return "0.5#";
            if (command.starts_with(":S")) return "1#";
            return "0#";
        });
    REQUIRE(mount->ok());
    zwo::ConnectionInfo info;
    info.type = zwo::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = mount->port();
    info.response_timeout_ms = 500;
    rig->fake = mount;
    rig->driver = zwo::create_zwo_telescope_with_site(0, info, 30.0, -100.0, {}, false, *rig->clock);
    rig->driver->set_connected(true);
    rig->await_poll();
    rig->hold_frame = [muted] { muted->store(true); };
    return rig;
}
#endif

#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
// The Rainbow Astro mount over FakeRainbowAstroMount on its own loopback listener, its motion on the rig's clock: the
// paused poll holds the frame (1 s period, frame max_age 3 s); the loss case darkens the mount (the socket stays open
// and nothing answers) and resumes the poll, so the fault latches after three silent polls and the link is lost once
// the latched fault has stood for util::kLinkStalenessBound. The holder keeps the clock alive until the mount, whose
// handler threads read it, has stopped.
std::unique_ptr<SnapshotRig> snapshot_rig_rainbowastro_telescope() {
    namespace ra = alpacacore::vendor::rainbowastro;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto mount = std::make_shared<alpacacore::test::FakeRainbowAstroMount>(*rig.clock);
    REQUIRE(mount->ok());
    rig.fake = std::make_shared<std::pair<std::shared_ptr<FakeTaskClock>, decltype(mount)>>(rig.clock, mount);
    rig.driver = ra::create_rainbowastro_telescope(0, mount->connection_info(100), {}, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    auto* driver = static_cast<alpacacore::TelescopeDriver*>(rig.driver.get());
    rig.hold_frame = [driver] { ra::set_status_poll_paused_for_testing(*driver, true); };
    rig.lose_link = [driver, mount] {
        mount->set_dark(true);
        ra::set_status_poll_paused_for_testing(*driver, false);
    };
    return rig_owner;
}
#endif

#ifdef ALPACACORE_ENABLE_JACKERY
// The Jackery drivers over the tier-2 unit on the rig's clock: the paused poll holds the frame (5 s period, frame
// max_age 8 s); the loss case silences the unit and resumes the poll, so the frame ages past the bound with every
// status query unanswered.
template <class Driver>
std::unique_ptr<SnapshotRig> snapshot_rig_jackery(DeviceType type) {
    namespace jackery = alpacacore::vendor::jackery;
    auto rig_owner = std::make_unique<SnapshotRig>();
    SnapshotRig& rig = *rig_owner;
    auto host = std::make_shared<JackeryHostUnit>();
    rig.fake = host;
    rig.driver = jackery_driver_over(type, host, false, *rig.clock);
    rig.driver->set_connected(true);
    rig.await_poll();
    auto* driver = static_cast<Driver*>(rig.driver.get());
    rig.hold_frame = [driver] { jackery::set_poll_paused_for_testing(*driver, true); };
    rig.lose_link = [driver, host] {
        host->unit->silence(true);
        jackery::set_poll_paused_for_testing(*driver, false);
    };
    return rig_owner;
}

std::unique_ptr<SnapshotRig> snapshot_rig_jackery_safetymonitor() {
    auto rig = snapshot_rig_jackery<alpacacore::SafetyMonitorDriver>(DeviceType::SafetyMonitor);
    // Decision 0009 rule 3: a lost link never reads safe, and IsSafe does not throw. The unit's battery (75 %) is above
    // the safe mark (25 %), so the baseline reads safe.
    rig->lost_answer = {{"IsSafe", 0.0}};
    return rig;
}

std::unique_ptr<SnapshotRig> snapshot_rig_jackery_switch() {
    return snapshot_rig_jackery<alpacacore::SwitchDriver>(DeviceType::Switch);
}
#endif

// One X(id, getters) per adopter this build compiles in. `id` is the roster id in contract_sweep.h.
// clang-format off
#ifdef ALPACACORE_ENABLE_SKYWATCHER
#define CS3_SKYWATCHER(X) X(skywatcher_telescope, snapshot_telescope_getters(true))
#else
#define CS3_SKYWATCHER(X)
#endif
#ifdef ALPACACORE_ENABLE_ZWO
#define CS3_ZWO(X) X(zwo_telescope, snapshot_telescope_getters(true))
#else
#define CS3_ZWO(X)
#endif
#ifdef ALPACACORE_ENABLE_CELESTRON
#define CS3_CELESTRON(X) X(celestron_telescope, snapshot_telescope_getters(true)) X(celestron_cgx_telescope, snapshot_telescope_getters(true)) X(celestron_focuser, snapshot_focuser_getters(false)) X(celestron_switch, snapshot_switch_getters())
#else
#define CS3_CELESTRON(X)
#endif
#ifdef ALPACACORE_ENABLE_BISQUE
#define CS3_BISQUE(X) X(bisque_telescope, snapshot_telescope_getters(false))
#else
#define CS3_BISQUE(X)
#endif
#ifdef ALPACACORE_ENABLE_SYNSCAN
#define CS3_SYNSCAN(X) X(synscan_telescope, snapshot_telescope_getters(true))
#else
#define CS3_SYNSCAN(X)
#endif
#ifdef ALPACACORE_ENABLE_IOPTRON
#define CS3_IOPTRON(X) X(ioptron_telescope, snapshot_telescope_getters(true))
#else
#define CS3_IOPTRON(X)
#endif
#ifdef ALPACACORE_ENABLE_ONSTEP
#define CS3_ONSTEP(X) X(onstep_telescope, snapshot_telescope_getters(true)) X(onstep_focuser, snapshot_focuser_getters()) X(onstep_rotator, snapshot_rotator_getters()) X(onstep_switch, snapshot_switch_getters())
#else
#define CS3_ONSTEP(X)
#endif
#ifdef ALPACACORE_ENABLE_GEMINI
#define CS3_GEMINI(X) X(gemini_focuser, snapshot_focuser_getters())
#else
#define CS3_GEMINI(X)
#endif
#ifdef ALPACACORE_ENABLE_QHY
#define CS3_QHY(X) X(qhy_focuser, snapshot_focuser_getters())
#else
#define CS3_QHY(X)
#endif
#ifdef ALPACACORE_ENABLE_SVBONY_FOCUSER
#define CS3_SVBONY_FOCUSER(X) X(svbony_focuser, snapshot_focuser_getters())
#else
#define CS3_SVBONY_FOCUSER(X)
#endif
#ifdef ALPACACORE_ENABLE_ASTROASIS
#define CS3_ASTROASIS(X) X(astroasis_focuser, snapshot_focuser_getters())
#else
#define CS3_ASTROASIS(X)
#endif
#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#define CS3_REMOTEALPACA(X) X(remotealpaca_observingconditions, snapshot_observingconditions_getters()) X(remotealpaca_safetymonitor, snapshot_safetymonitor_getters()) X(remotealpaca_rotator, snapshot_rotator_getters()) X(remotealpaca_filterwheel, snapshot_filterwheel_getters()) X(remotealpaca_switch, snapshot_switch_getters()) X(remotealpaca_telescope, snapshot_telescope_getters(true)) X(remotealpaca_focuser, snapshot_focuser_getters()) X(remotealpaca_covercalibrator, snapshot_covercalibrator_getters()) X(remotealpaca_dome, snapshot_dome_getters()) X(remotealpaca_camera, snapshot_camera_getters())
#else
#define CS3_REMOTEALPACA(X)
#endif
#ifdef ALPACACORE_ENABLE_JACKERY
#define CS3_JACKERY(X) X(jackery_safetymonitor, snapshot_safetymonitor_getters()) X(jackery_switch, snapshot_switch_getters())
#else
#define CS3_JACKERY(X)
#endif
#ifdef ALPACACORE_ENABLE_PEGASUSASTRO
#define CS3_PEGASUSASTRO(X) X(pegasusastro_rotator, snapshot_rotator_getters())
#else
#define CS3_PEGASUSASTRO(X)
#endif
#ifdef ALPACACORE_ENABLE_ALNITAK
#define CS3_ALNITAK(X) X(alnitak_covercalibrator, snapshot_covercalibrator_getters())
#else
#define CS3_ALNITAK(X)
#endif
#ifdef ALPACACORE_ENABLE_DEEPSKYDAD
#define CS3_DEEPSKYDAD(X) X(deepskydad_covercalibrator, snapshot_covercalibrator_getters())
#else
#define CS3_DEEPSKYDAD(X)
#endif
#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
#define CS3_PRIMALUCELAB(X) X(primalucelab_covercalibrator, snapshot_covercalibrator_getters()) X(primalucelab_covercalibrator_giotto, snapshot_covercalibrator_getters())
#else
#define CS3_PRIMALUCELAB(X)
#endif
#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
#define CS3_RAINBOWASTRO(X) X(rainbowastro_telescope, snapshot_telescope_getters(true))
#else
#define CS3_RAINBOWASTRO(X)
#endif
#define CONTRACT_SWEEP_SNAPSHOT_ADOPTERS(X) \
    CS3_ZWO(X) CS3_SKYWATCHER(X) CS3_CELESTRON(X) CS3_BISQUE(X) CS3_SYNSCAN(X) CS3_IOPTRON(X) CS3_ONSTEP(X) CS3_GEMINI(X) CS3_QHY(X) CS3_SVBONY_FOCUSER(X) \
        CS3_ASTROASIS(X) CS3_REMOTEALPACA(X) CS3_DEEPSKYDAD(X) CS3_PRIMALUCELAB(X) CS3_JACKERY(X) CS3_RAINBOWASTRO(X) CS3_PEGASUSASTRO(X) CS3_ALNITAK(X)
// clang-format on

// Every getter must answer on the live link first: a getter that throws here is a setup defect of the hook,
// never dropped from the list (the Bisque Slewing exclusion is the ADR's, stated in the rig).
std::vector<double> snapshot_baseline(SnapshotRig& rig, const std::vector<SnapshotGetter>& getters) {
    std::vector<double> values;
    for (const auto& g : getters) {
        if (std::find(rig.left_out.begin(), rig.left_out.end(), g.name) != rig.left_out.end()) {
            values.push_back(0.0);
            continue;
        }
        INFO("baseline getter " << g.name);
        double value = 0.0;
        REQUIRE_NOTHROW(value = g.read(*rig.driver));
        values.push_back(value);
    }
    REQUIRE(rig.driver->get_connected());
    REQUIRE(snapshot_has_time_stamp(*rig.driver));
    return values;
}

[[maybe_unused]] void snapshot_stale_is_served(SnapshotRig& rig, const std::vector<SnapshotGetter>& getters) {
    REQUIRE(rig.driver != nullptr);
    const auto baseline = snapshot_baseline(rig, getters);
    rig.hold_frame();
    rig.pass(kSnapshotStaleStep);
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().empty());
    for (std::size_t i = 0; i < getters.size(); ++i) {
        if (std::find(rig.left_out.begin(), rig.left_out.end(), getters[i].name) != rig.left_out.end()) continue;
        INFO(getters[i].name << " past max_age and under the bound must still be served");
        double value = 0.0;
        CHECK_NOTHROW(value = getters[i].read(*rig.driver));
        CHECK(value == Catch::Approx(baseline[i]).margin(kSnapshotValueMargin));
    }
    CHECK(snapshot_has_time_stamp(*rig.driver));
}

[[maybe_unused]] void snapshot_lose_link(SnapshotRig& rig) {
    if (rig.lose_link) {
        rig.lose_link();
    } else {
        rig.hold_frame();
    }
    for (int i = 0; i < kSnapshotLatchPolls; ++i) rig.pass(snap_chrono::seconds(1));
    rig.pass(kSnapshotLostStep);
    if (rig.tick) rig.tick();
}

[[maybe_unused]] void snapshot_past_bound_stops_serving(SnapshotRig& rig, const std::vector<SnapshotGetter>& getters) {
    REQUIRE(rig.driver != nullptr);
    const auto baseline = snapshot_baseline(rig, getters);
    snapshot_lose_link(rig);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_device_state().empty());
    for (std::size_t i = 0; i < getters.size(); ++i) {
        const auto& g = getters[i];
        if (std::find(rig.left_out.begin(), rig.left_out.end(), g.name) != rig.left_out.end()) continue;
        if (const auto answer = rig.lost_answer.find(g.name); answer != rig.lost_answer.end()) {
            INFO(g.name << " past the link-loss bound must answer " << answer->second << " without throwing");
            double value = 0.0;
            CHECK_NOTHROW(value = g.read(*rig.driver));
            CHECK(value == answer->second);
            REQUIRE(i < baseline.size());
            CHECK(baseline[i] != answer->second);
            continue;
        }
        INFO(g.name << " past the link-loss bound must throw NotConnected");
        try {
            (void)g.read(*rig.driver);
            FAIL_CHECK("no throw");
        } catch (const AlpacaException& e) {
            CHECK(e.error_code() == alpacacore::AlpacaError::NotConnected);
        }
    }
}

}  // namespace

#define CS3_CASE(id, getters)                                                                                    \
    TEST_CASE("Contract sweep snapshot - " #id " - a stale frame is served, never refused",                      \
              "[contract][snapshot][" #id "]") {                                                                 \
        auto rig_owner = snapshot_rig_##id();                                                                    \
        snapshot_stale_is_served(*rig_owner, getters);                                                           \
    }                                                                                                            \
    TEST_CASE("Contract sweep snapshot - " #id " - past the link-loss bound the getters stop serving the frame", \
              "[contract][snapshot][" #id "]") {                                                                 \
        auto rig_owner = snapshot_rig_##id();                                                                    \
        snapshot_past_bound_stops_serving(*rig_owner, getters);                                                  \
    }
CONTRACT_SWEEP_SNAPSHOT_ADOPTERS(CS3_CASE)
#undef CS3_CASE

// ---------------------------------------------------------------------------
// Lost link (issue #4020): a client's Connect relinks a lost device, and a Disconnect recorded before that Connect ran
// is newer. The Disconnect wins and does what a Disconnect of a lost link does: LinkFault, the loss reason, is empty
// after it (decision 0009 rule 5). Every tier-2 host is in one of three lists: the snapshot adopters lose the link
// through their rig, CONTRACT_SWEEP_LINK_LOSS_HOSTS names the recipe of each other host, and
// CONTRACT_SWEEP_NO_LINK_HOSTS the hosts with no link to lose. check_link_loss_hosts() pins the lists to the
// tier-2 hosts.
// ---------------------------------------------------------------------------

namespace {

// The loss of a driver whose poll is held: a getter finds the frame past the loss bound and latches the loss, so
// Connected reads false before the poll's on_lost() has run.
[[maybe_unused]] void getter_finds_the_loss(SnapshotRig& rig, const std::vector<SnapshotGetter>& getters) {
    rig.hold_frame();
    rig.pass(kSnapshotLostStep);
    for (const auto& g : getters) {
        try {
            (void)g.read(*rig.driver);
        } catch (const AlpacaException&) {
        }
    }
    REQUIRE_FALSE(rig.driver->get_connected());
}

[[maybe_unused]] void overtaking_disconnect_wins(AlpacaDriver& driver, const std::function<void()>& step) {
    alpacacore::test::disconnect_overtakes_connect(driver, step);
    CHECK(driver.get_link_fault().empty());
    CHECK(driver.get_last_connect_error().empty());  // the Connect stood down; it did not try the lost device first
}

[[maybe_unused]] void disconnect_wins_over_a_lost_link(AlpacaDriver& driver, const std::function<void()>& step) {
    REQUIRE(alpacacore::test::wait_until([&] {
        step();
        return !driver.get_connected();
    }));
    INFO("the loss: " << driver.get_link_fault());
    REQUIRE_FALSE(driver.get_link_fault().empty());
    overtaking_disconnect_wins(driver, step);
}

struct LinkLoss {
    std::function<Hosted()> host;  // a connectable driver over its fake
    std::function<void(Hosted&)> lose;
    // One step to the driver's sight of the loss: a call to the device, or the driver's clock moved.
    std::function<void(Hosted&)> step = [](Hosted&) {};
};

[[maybe_unused]] void case_link_loss(LinkLoss loss) {
    Hosted hosted = loss.host();
    hosted.driver->set_connected(true);
    REQUIRE(hosted.driver->get_connected());
    loss.lose(hosted);
    disconnect_wins_over_a_lost_link(*hosted.driver, [&] { loss.step(hosted); });
}

// One call to the device; what it throws is the loss.
[[maybe_unused]] void try_call(void (*call)(AlpacaDriver&), AlpacaDriver& driver) {
    try {
        call(driver);
    } catch (const AlpacaException&) {
    }
}

// The tier-2 host `h`, its link lost by `lose` on the fake. `call` is for a driver that finds the loss in a call.
template <class Fake>
LinkLoss link_loss(const Tier2Host& h, void (*lose)(Fake&), void (*call)(AlpacaDriver&) = nullptr) {
    LinkLoss loss;
    loss.host = [connectable = h.connectable] { return connectable(false); };
    loss.lose = [lose](Hosted& hosted) { lose(*static_cast<Fake*>(hosted.fake.get())); };
    if (call != nullptr) {
        loss.step = [call](Hosted& hosted) { try_call(call, *hosted.driver); };
    }
    return loss;
}

// A host built on its own task clock, for a driver whose loss needs that clock to move: `step` moves it, then calls the
// device.
template <class Fake>
struct OnClock {
    FakeTaskClock clock;
    Fake fake;
};
template <class Fake>
LinkLoss link_loss_on_clock(std::unique_ptr<AlpacaDriver> (*make)(OnClock<Fake>&), void (*lose)(Fake&),
                            std::chrono::seconds step, void (*call)(AlpacaDriver&) = nullptr) {
    LinkLoss loss;
    loss.host = [make] { return host_over(std::make_shared<OnClock<Fake>>(), make); };
    loss.lose = [lose](Hosted& hosted) { lose(static_cast<OnClock<Fake>*>(hosted.fake.get())->fake); };
    loss.step = [step, call](Hosted& hosted) {
        static_cast<OnClock<Fake>*>(hosted.fake.get())->clock.advance(step);
        if (call != nullptr) try_call(call, *hosted.driver);
    };
    return loss;
}

[[maybe_unused]] void read_focuser(AlpacaDriver& d) { (void)static_cast<alpacacore::FocuserDriver&>(d).get_position(); }
[[maybe_unused]] void read_rotator(AlpacaDriver& d) {
    (void)static_cast<alpacacore::RotatorDriver&>(d).get_mechanical_position();
}
[[maybe_unused]] void read_filterwheel(AlpacaDriver& d) {
    (void)static_cast<alpacacore::FilterWheelDriver&>(d).get_position();
}
[[maybe_unused]] void read_switch(AlpacaDriver& d) {
    (void)static_cast<alpacacore::SwitchDriver&>(d).get_switch_value(0);
}
[[maybe_unused]] void read_cover(AlpacaDriver& d) {
    (void)static_cast<alpacacore::CoverCalibratorDriver&>(d).get_calibrator_state();
}
[[maybe_unused]] void read_camera(AlpacaDriver& d) { (void)static_cast<alpacacore::CameraDriver&>(d).get_gain(); }

#ifdef ALPACACORE_ENABLE_ZWO
LinkLoss link_loss_zwo_camera() {
    return link_loss<alpacacore::test::FakeZWOSDK>(
        tier2_host_zwo_camera(), [](auto& sdk) { sdk.removed = true; }, read_camera);
}
LinkLoss link_loss_zwo_filterwheel() {
    return link_loss<alpacacore::test::FakeZWOEFWSDK>(
        tier2_host_zwo_filterwheel(), [](auto& sdk) { sdk.remove(); }, read_filterwheel);
}
LinkLoss link_loss_zwo_focuser() {
    return link_loss<alpacacore::test::FakeZWOEAFSDK>(
        tier2_host_zwo_focuser(), [](auto& sdk) { sdk.remove(); }, read_focuser);
}
LinkLoss link_loss_zwo_rotator() {
    return link_loss<alpacacore::test::FakeZWOCAASDK>(
        tier2_host_zwo_rotator(), [](auto& sdk) { sdk.remove(); }, read_rotator);
}
LinkLoss link_loss_zwo_switch() {
    return link_loss<ZwoDewHold>(tier2_host_zwo_switch(), [](auto& dew) { dew.fake.removed = true; }, read_switch);
}
#endif

#ifdef ALPACACORE_ENABLE_CELESTRON
LinkLoss link_loss_celestron_cgx_tcp_telescope() {
    using Adapter = alpacacore::test::FakeCelestronAuxTcpAdapter;
    // A position read of the RA motor (0x10, command 0x01) meets a closed connection. The second one from now: the
    // poll can send one between the count and the script.
    return link_loss<Adapter>(tier2_host_celestron_cgx_tcp_telescope(), [](Adapter& adapter) {
        adapter.script(0x10, 0x01, adapter.count(0x10, 0x01) + 2, Adapter::Fault::Close);
    });
}
#endif

#ifdef ALPACACORE_ENABLE_SKYWATCHER
LinkLoss link_loss_skywatcher_telescope_serial() {
    return link_loss<alpacacore::test::FakeSkyWatcherSerialBoard>(tier2_host_skywatcher_telescope_serial(),
                                                                  [](auto& board) { board.sever_link(); });
}

// The SynLink's link is its SARADC's sysfs file.
LinkLoss link_loss_skywatcher_switch() {
    return link_loss_on_clock<alpacacore::test::FakeSynlinkSysfs>(
        [](auto& s) -> std::unique_ptr<AlpacaDriver> {
            return sw::create_synlink_switch(0, sw::SynlinkSwitchConfig{}, s.fake, s.clock);
        },
        [](auto& sysfs) { sysfs.erase("/sys/bus/iio/devices/iio:device0/in_voltage1_raw"); }, std::chrono::seconds(5));
}
#endif

#ifdef ALPACACORE_ENABLE_IOPTRON
LinkLoss link_loss_ioptron_focuser() {
    return link_loss<alpacacore::test::FakeIoptronIeaf>(
        tier2_host_ioptron_focuser(), [](auto& ieaf) { ieaf.unplug(); }, read_focuser);
}
LinkLoss link_loss_ioptron_filterwheel() {
    return link_loss<alpacacore::test::FakeIoptronIeaf>(
        tier2_host_ioptron_filterwheel(), [](auto& iefw) { iefw.unplug(); }, read_filterwheel);
}
LinkLoss link_loss_ifr_focuser() {
    return link_loss<alpacacore::test::FakeIoptronIfr>(
        tier2_host_ifr_focuser(), [](auto& ifr) { ifr.unplug(); }, read_focuser);
}
LinkLoss link_loss_ifr_rotator() {
    return link_loss<alpacacore::test::FakeIoptronIfr>(
        tier2_host_ifr_rotator(), [](auto& ifr) { ifr.unplug(); }, read_rotator);
}
LinkLoss link_loss_iguider_camera() {
    return link_loss<IGuiderV4L2Hold>(tier2_host_iguider_camera(), [](auto& v4l2) { v4l2.fake.unplugged = true; });
}
#endif

#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
LinkLoss link_loss_primalucelab_focuser() {
    return link_loss<alpacacore::test::FakePrimaLuceLab>(
        tier2_host_primalucelab_focuser(), [](auto& unit) { unit.unplug(); }, read_focuser);
}
LinkLoss link_loss_primalucelab_rotator() {
    return link_loss<alpacacore::test::FakePrimaLuceLab>(
        tier2_host_primalucelab_rotator(), [](auto& unit) { unit.unplug(); }, read_rotator);
}
LinkLoss link_loss_primalucelab_observingconditions() {
    return link_loss<alpacacore::test::FakePrimaLuceLabEcco>(tier2_host_primalucelab_observingconditions(),
                                                             [](auto& ecco) { ecco.sever_link(); });
}
#endif

#if defined(ALPACACORE_ENABLE_WEEWX) || defined(ALPACACORE_ENABLE_OPENWEATHER) || \
    defined(ALPACACORE_ENABLE_OPENMETEO) || defined(ALPACACORE_ENABLE_ALLSKY)
// A weather source polled over HTTP loses its link when its fault stands past the staleness bound.
struct HttpOnClock {
    FakeTaskClock clock;
    std::shared_ptr<alpacacore::test::FakeHttpClient> http;
};
template <class Fake>
void step_http_poll(Hosted& hosted) {
    auto& clock = static_cast<Fake*>(hosted.fake.get())->clock;
    clock.advance(std::chrono::seconds(60));
    (void)clock.wait_for_woken_settled(std::chrono::seconds(5));
}
template <class Fake>
void refuse_http(Hosted& hosted) {
    static_cast<Fake*>(hosted.fake.get())->http->refuse_next(1000000);
}
#endif

#ifdef ALPACACORE_ENABLE_WEEWX
LinkLoss link_loss_weewx_observingconditions() {
    LinkLoss loss;
    loss.host = [] {
        auto fake = std::make_shared<HttpOnClock>();
        fake->http = std::make_shared<alpacacore::test::FakeHttpClient>([] {
            return R"({"lcd_datasheet":{"current":{"outTemp":{"value":50.0,"units":"\u00b0F"},"dateTime":{"value":)" +
                   std::to_string(static_cast<long long>(std::time(nullptr))) + "}}}}";
        });
        return host_over(fake, [](HttpOnClock& f) -> std::unique_ptr<AlpacaDriver> {
            alpacacore::vendor::weewx::WeeWxHttpConfig config;
            config.url = "http://127.0.0.1:11111/weewx.json";
            return alpacacore::vendor::weewx::create_weewx_observingconditions(0, config, f.http->client(), f.clock);
        });
    };
    loss.lose = refuse_http<HttpOnClock>;
    loss.step = step_http_poll<HttpOnClock>;
    return loss;
}
#endif

#ifdef ALPACACORE_ENABLE_OPENMETEO
LinkLoss link_loss_openmeteo_observingconditions() {
    LinkLoss loss;
    loss.host = [] {
        auto fake = std::make_shared<HttpOnClock>();
        fake->http = std::make_shared<alpacacore::test::FakeHttpClient>([] {
            return R"({"current":{"interval":900,"temperature_2m":10.0,"time":)" +
                   std::to_string(static_cast<long long>(std::time(nullptr))) + "}}";
        });
        return host_over(fake, [](HttpOnClock& f) -> std::unique_ptr<AlpacaDriver> {
            alpacacore::vendor::openmeteo::OpenMeteoConfig config;
            return alpacacore::vendor::openmeteo::create_openmeteo_observingconditions(0, config, f.http->client(),
                                                                                       f.clock);
        });
    };
    loss.lose = refuse_http<HttpOnClock>;
    loss.step = step_http_poll<HttpOnClock>;
    return loss;
}
#endif
#ifdef ALPACACORE_ENABLE_OPENWEATHER
LinkLoss link_loss_openweather_observingconditions() {
    LinkLoss loss;
    loss.host = [] {
        auto fake = std::make_shared<HttpOnClock>();
        fake->http = std::make_shared<alpacacore::test::FakeHttpClient>([] {
            return R"({"main":{"temp":10.0,"humidity":50,"grnd_level":962},"dt":)" +
                   std::to_string(static_cast<long long>(std::time(nullptr))) + "}";
        });
        return host_over(fake, [](HttpOnClock& f) -> std::unique_ptr<AlpacaDriver> {
            alpacacore::vendor::openweather::OpenWeatherConfig config;
            config.api_key = "0123456789abcdef0123456789abcdef";
            return alpacacore::vendor::openweather::create_openweather_observingconditions(0, config, f.http->client(),
                                                                                           f.clock);
        });
    };
    loss.lose = refuse_http<HttpOnClock>;
    loss.step = step_http_poll<HttpOnClock>;
    return loss;
}
#endif

#ifdef ALPACACORE_ENABLE_ALLSKY
LinkLoss link_loss_allsky_observingconditions() {
    LinkLoss loss;
    loss.host = [connectable = tier2_host_allsky_observingconditions().connectable] { return connectable(false); };
    loss.lose = refuse_http<AllskyTier2Fake>;
    loss.step = step_http_poll<AllskyTier2Fake>;
    return loss;
}
#endif

#ifdef ALPACACORE_ENABLE_GEMINI
LinkLoss link_loss_gemini_covercalibrator() {
    return link_loss<alpacacore::test::FakeGeminiFlatPanel>(
        tier2_host_gemini_covercalibrator(), [](auto& panel) { panel.unplug(); }, read_cover);
}
LinkLoss link_loss_gemini_covercalibrator_v2() {
    return link_loss<alpacacore::test::FakeGeminiFlatPanelRev2>(
        tier2_host_gemini_covercalibrator_v2(), [](auto& panel) { panel.unplug(); }, read_cover);
}
LinkLoss link_loss_gemini_covercalibrator_lite() {
    return link_loss<alpacacore::test::FakeGeminiFlatPanelLite>(
        tier2_host_gemini_covercalibrator_lite(), [](auto& panel) { panel.unplug(); }, read_cover);
}
LinkLoss link_loss_gemini_switch() {
    return link_loss<alpacacore::test::FakeGeminiPdh>(tier2_host_gemini_switch(), [](auto& pdh) { pdh.sever_link(); });
}
#endif

#ifdef ALPACACORE_ENABLE_QHY
LinkLoss link_loss_qhy_camera() {
    return link_loss_on_clock<QhySdkHold>(
        [](auto& s) -> std::unique_ptr<AlpacaDriver> {
            // A cooled camera: its temperature poll finds the loss.
            s.fake.fake.cameras = {alpacacore::test::FakeQHYSDK::default_cooled_camera("fake-qhy-0", "FakeQHY600")};
            return alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", s.fake.sdk, s.clock);
        },
        [](auto& sdk) { sdk.fake.set_pulled(true); }, std::chrono::seconds(1));
}
LinkLoss link_loss_qhy_filterwheel() {
    return link_loss<alpacacore::test::FakeQhyCfw3>(
        tier2_host_qhy_filterwheel(), [](auto& wheel) { wheel.sever(); }, read_filterwheel);
}
LinkLoss link_loss_qhy_filterwheel_sdk() {
    return link_loss<QhySdkHold>(
        tier2_host_qhy_filterwheel_sdk(), [](auto& sdk) { sdk.fake.set_pulled(true); }, read_filterwheel);
}
#endif

#ifdef ALPACACORE_ENABLE_TOUPTEK
LinkLoss link_loss_touptek_camera() {
    return link_loss<ToupTekSdkHold>(
        tier2_host_touptek_camera(), [](auto& sdk) { sdk.fake.set_device_gone(true); }, read_camera);
}
// The accessories lose the link when three failed reads latch the fault and it stands past the staleness bound.
LinkLoss link_loss_touptek_switch_thermal() {
    return link_loss_on_clock<ToupTekSdkHold>(
        [](auto& s) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, s.fake.sdk, s.clock);
        },
        [](auto& sdk) { sdk.fake.set_device_gone(true); }, std::chrono::seconds(5), read_switch);
}
LinkLoss link_loss_touptek_filterwheel() {
    return link_loss_on_clock<ToupTekWheelHold>(
        [](auto& s) -> std::unique_ptr<AlpacaDriver> {
            s.clock.set_sleeps_advance(true);  // the connect polls the slot with 100 ms sleeps
            return alpacacore::vendor::touptek::create_touptek_filterwheel_by_index(0, 0, s.fake.sdk, s.clock);
        },
        [](auto& sdk) { sdk.fake.set_device_gone(true); }, std::chrono::seconds(5), read_filterwheel);
}
LinkLoss link_loss_touptek_focuser() {
    return link_loss_on_clock<ToupTekFocuserHold>(
        [](auto& s) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::touptek::create_touptek_focuser_by_index(0, 0, s.fake.sdk, s.clock);
        },
        [](auto& sdk) { sdk.fake.set_device_gone(true); }, std::chrono::seconds(5), read_focuser);
}
#endif

#ifdef ALPACACORE_ENABLE_ALTAIR
LinkLoss link_loss_altair_camera() {
    return link_loss<ToupTekSdkHold>(
        tier2_host_altair_camera(), [](auto& sdk) { sdk.fake.set_device_gone(true); }, read_camera);
}
#endif

#ifdef ALPACACORE_ENABLE_PLAYERONE
LinkLoss link_loss_playerone_camera() {
    return link_loss<alpacacore::test::FakePlayerOneSDK>(
        tier2_host_playerone_camera(), [](auto& sdk) { sdk.set_id_forgotten(true); }, read_camera);
}
LinkLoss link_loss_ioptron_camera() {
    return link_loss<alpacacore::test::FakePlayerOneSDK>(
        tier2_host_ioptron_camera(), [](auto& sdk) { sdk.set_id_forgotten(true); }, read_camera);
}
LinkLoss link_loss_playerone_filterwheel() {
    return link_loss<alpacacore::test::FakePlayerOnePWSDK>(
        tier2_host_playerone_filterwheel(), [](auto& sdk) { sdk.set_removed(true); }, read_filterwheel);
}
LinkLoss link_loss_playerone_switch() {
    return link_loss<alpacacore::test::FakePlayerOneSDK>(
        tier2_host_playerone_switch(), [](auto& sdk) { sdk.set_id_forgotten(true); }, read_switch);
}
#endif

#ifdef ALPACACORE_ENABLE_SVBONY
LinkLoss link_loss_svbony_camera() {
    return link_loss<alpacacore::test::FakeSVBSDK>(
        tier2_host_svbony_camera(), [](auto& sdk) { sdk.fail_with_removal("get_control_value"); }, read_camera);
}
#endif

#ifdef ALPACACORE_ENABLE_SVBONY_POWER
LinkLoss link_loss_svbony_switch() {
    return link_loss<alpacacore::test::FakeSvbonySv241>(tier2_host_svbony_switch(),
                                                        [](auto& box) { box.sever_link(); });
}
#endif

#ifdef ALPACACORE_ENABLE_GPHOTO
// An exposure is what finds a GPhoto camera gone. before_call is set before the driver exists (the fake's rule),
// so a flag arms it.
struct GPhotoGone {
    std::atomic<bool> gone{false};
    GPhotoSdkHold sdk;
};
LinkLoss link_loss_gphoto_camera() {
    LinkLoss loss;
    loss.host = [] {
        auto camera = std::make_shared<GPhotoGone>();
        camera->sdk.fake.before_call = [raw = camera.get()](const std::string& name) {
            if (raw->gone && name != "close_camera") {
                throw alpacacore::vendor::gphoto::GPhotoDeviceGoneException("no such USB device",
                                                                            alpacacore::AlpacaError::DriverException);
            }
        };
        return host_over(camera, [](GPhotoGone& c) -> std::unique_ptr<AlpacaDriver> {
            return alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, c.sdk.sdk, c.sdk.decoder);
        });
    };
    loss.lose = [](Hosted& hosted) { static_cast<GPhotoGone*>(hosted.fake.get())->gone = true; };
    loss.step = [](Hosted& hosted) {
        try_call([](AlpacaDriver& d) { static_cast<alpacacore::CameraDriver&>(d).start_exposure(0.01, true); },
                 *hosted.driver);
    };
    return loss;
}
#endif

#ifdef ALPACACORE_ENABLE_WANDERERASTRO
LinkLoss link_loss_wandererastro_covercalibrator() {
    return link_loss<alpacacore::test::FakeSerialStreamer>(tier2_host_wandererastro_covercalibrator(),
                                                           [](auto& cover) { cover.sever_link(); });
}
LinkLoss link_loss_wandererastro_filterwheel() {
    return link_loss<alpacacore::test::FakeSerialStreamer>(tier2_host_wandererastro_filterwheel(),
                                                           [](auto& wheel) { wheel.sever_link(); });
}
LinkLoss link_loss_wandererastro_switch() {
    return link_loss<alpacacore::test::FakeSerialStreamer>(tier2_host_wandererastro_switch(),
                                                           [](auto& box) { box.sever_link(); });
}
LinkLoss link_loss_wandererastro_rotator() {
    return link_loss<alpacacore::test::FakeWandererRotator>(tier2_host_wandererastro_rotator(),
                                                            [](auto& rotator) { rotator.sever_link(); });
}
#endif

}  // namespace

// clang-format off
#ifdef ALPACACORE_ENABLE_ZWO
#define CLL_ZWO(X) X(zwo_camera) X(zwo_filterwheel) X(zwo_focuser) X(zwo_rotator) X(zwo_switch)
#define CNL_ZWO(X) X(zwo_switch_asiair) X(zwo_switch_asiair_plus)
#else
#define CLL_ZWO(X)
#define CNL_ZWO(X)
#endif
#ifdef ALPACACORE_ENABLE_CELESTRON
#define CLL_CELESTRON(X) X(celestron_cgx_tcp_telescope)
#else
#define CLL_CELESTRON(X)
#endif
#ifdef ALPACACORE_ENABLE_SKYWATCHER
#define CLL_SKYWATCHER(X) X(skywatcher_telescope_serial) X(skywatcher_switch)
#else
#define CLL_SKYWATCHER(X)
#endif
#ifdef ALPACACORE_ENABLE_IOPTRON
#define CLL_IOPTRON(X) X(ioptron_focuser) X(ioptron_filterwheel) X(ifr_focuser) X(ifr_rotator) X(iguider_camera)
#define CNL_IOPTRON(X) CS2_IOPTRON_POWERBOX_ID(X)
#else
#define CLL_IOPTRON(X)
#define CNL_IOPTRON(X)
#endif
#if defined(ALPACACORE_ENABLE_IOPTRON) && defined(ALPACACORE_IOPTRON_POWERBOX)
#define CS2_IOPTRON_POWERBOX_ID(X) X(ioptron_switch)
#else
#define CS2_IOPTRON_POWERBOX_ID(X)
#endif
#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
#define CLL_PRIMALUCELAB(X) X(primalucelab_focuser) X(primalucelab_rotator) X(primalucelab_observingconditions)
#else
#define CLL_PRIMALUCELAB(X)
#endif
#ifdef ALPACACORE_ENABLE_WEEWX
#define CLL_WEEWX(X) X(weewx_observingconditions)
#else
#define CLL_WEEWX(X)
#endif
#ifdef ALPACACORE_ENABLE_OPENMETEO
#define CLL_OPENMETEO(X) X(openmeteo_observingconditions)
#else
#define CLL_OPENMETEO(X)
#endif
#ifdef ALPACACORE_ENABLE_OPENWEATHER
#define CLL_OPENWEATHER(X) X(openweather_observingconditions)
#else
#define CLL_OPENWEATHER(X)
#endif
#ifdef ALPACACORE_ENABLE_ALLSKY
#define CLL_ALLSKY(X) X(allsky_observingconditions)
#else
#define CLL_ALLSKY(X)
#endif
#ifdef ALPACACORE_ENABLE_GEMINI
#define CLL_GEMINI(X) X(gemini_covercalibrator) X(gemini_covercalibrator_v2) X(gemini_covercalibrator_lite) X(gemini_switch)
#else
#define CLL_GEMINI(X)
#endif
#ifdef ALPACACORE_ENABLE_QHY
#define CLL_QHY(X) X(qhy_camera) X(qhy_filterwheel) X(qhy_filterwheel_sdk)
#else
#define CLL_QHY(X)
#endif
#ifdef ALPACACORE_ENABLE_TOUPTEK
#define CLL_TOUPTEK(X) X(touptek_camera) X(touptek_switch_thermal) X(touptek_filterwheel) X(touptek_focuser)
#else
#define CLL_TOUPTEK(X)
#endif
#if defined(ALPACACORE_ENABLE_TOUPTEK) && defined(ALPACACORE_TOUPTEK_STELLAVITA)
#define CNL_TOUPTEK(X) X(touptek_switch)
#else
#define CNL_TOUPTEK(X)
#endif
#ifdef ALPACACORE_ENABLE_ALTAIR
#define CLL_ALTAIR(X) X(altair_camera)
#else
#define CLL_ALTAIR(X)
#endif
#ifdef ALPACACORE_ENABLE_PLAYERONE
#define CLL_PLAYERONE(X) X(playerone_camera) X(ioptron_camera) X(playerone_filterwheel) X(playerone_switch)
#else
#define CLL_PLAYERONE(X)
#endif
#ifdef ALPACACORE_ENABLE_SVBONY
#define CLL_SVBONY(X) X(svbony_camera)
#else
#define CLL_SVBONY(X)
#endif
#ifdef ALPACACORE_ENABLE_SVBONY_POWER
#define CLL_SVBONY_POWER(X) X(svbony_switch)
#else
#define CLL_SVBONY_POWER(X)
#endif
#ifdef ALPACACORE_ENABLE_GPHOTO
#define CLL_GPHOTO(X) X(gphoto_camera)
#else
#define CLL_GPHOTO(X)
#endif
#ifdef ALPACACORE_ENABLE_WANDERERASTRO
#define CLL_WANDERERASTRO(X) X(wandererastro_covercalibrator) X(wandererastro_filterwheel) X(wandererastro_switch) X(wandererastro_rotator)
#else
#define CLL_WANDERERASTRO(X)
#endif
#define CONTRACT_SWEEP_LINK_LOSS_HOSTS(X) \
    CLL_ZWO(X) CLL_CELESTRON(X) CLL_SKYWATCHER(X) CLL_IOPTRON(X) CLL_PRIMALUCELAB(X) CLL_WEEWX(X) CLL_OPENWEATHER(X) CLL_OPENMETEO(X) \
        CLL_ALLSKY(X) CLL_GEMINI(X) CLL_QHY(X) CLL_TOUPTEK(X) CLL_ALTAIR(X) CLL_PLAYERONE(X) CLL_SVBONY(X) \
        CLL_SVBONY_POWER(X) CLL_GPHOTO(X) CLL_WANDERERASTRO(X)
// The power ports of the host board itself, on its own GPIO chip: nothing to unplug, and these drivers have no lost
// link (get_link_fault() is the interface's empty default).
#define CONTRACT_SWEEP_NO_LINK_HOSTS(X) CNL_ZWO(X) CNL_IOPTRON(X) CNL_TOUPTEK(X)
// clang-format on

// Falsified by: async_connectable.h consume_pending_disconnect() clearing pending_disconnect_ on every call (the
// Connect that finds the Disconnect returns, and nothing runs the Disconnect). A driver that drops the lost session
// before that gate passes this one, and fails with consume_pending_disconnect() returning false (the Connect relinks).
// The getterloss cases: a driver's set_connected() giving that gate its raw connected flag, not its link-aware value.
#define CLL_NAME(id) "Contract sweep lost link - " #id " - a Disconnect that overtakes the Connect clears the loss"
#define CLL_CASE(id) \
    TEST_CASE(CLL_NAME(id), "[contract][lostlink][" #id "]") { case_link_loss(link_loss_##id()); }
CONTRACT_SWEEP_LINK_LOSS_HOSTS(CLL_CASE)
#undef CLL_CASE
#define CLL_GETTER_NAME(id) \
    "Contract sweep lost link - " #id " - a Disconnect overtakes the Connect after a getter found the loss"
#define CLL_SNAPSHOT_CASE(id, getters)                                                                               \
    TEST_CASE(CLL_NAME(id), "[contract][lostlink][" #id "]") {                                                       \
        auto rig_owner = snapshot_rig_##id();                                                                        \
        REQUIRE(rig_owner->driver != nullptr);                                                                       \
        snapshot_lose_link(*rig_owner);                                                                              \
        disconnect_wins_over_a_lost_link(*rig_owner->driver,                                                         \
                                         [&] { rig_owner->clock->advance(snap_chrono::seconds(1)); });               \
    }                                                                                                                \
    TEST_CASE(CLL_GETTER_NAME(id), "[contract][lostlink][getterloss][" #id "]") {                                    \
        auto rig_owner = snapshot_rig_##id();                                                                        \
        REQUIRE(rig_owner->driver != nullptr);                                                                       \
        getter_finds_the_loss(*rig_owner, getters);                                                                  \
        overtaking_disconnect_wins(*rig_owner->driver, [&] { rig_owner->clock->advance(snap_chrono::seconds(1)); }); \
    }
CONTRACT_SWEEP_SNAPSHOT_ADOPTERS(CLL_SNAPSHOT_CASE)
#undef CLL_SNAPSHOT_CASE

// Every tier-2 host is in one of the three lists, once.
void check_link_loss_hosts() {
    std::map<std::string, int> listed;
#define CLL_COUNT(id, ...) ++listed[#id];
    CONTRACT_SWEEP_SNAPSHOT_ADOPTERS(CLL_COUNT)
    CONTRACT_SWEEP_LINK_LOSS_HOSTS(CLL_COUNT)
    CONTRACT_SWEEP_NO_LINK_HOSTS(CLL_COUNT)
#undef CLL_COUNT
    std::map<std::string, int> hosts;
#define CLL_HOST(id, kind) ++hosts[#id];
    CONTRACT_SWEEP_TIER2_HOSTS(CLL_HOST)
#undef CLL_HOST
    CHECK(listed == hosts);
}
