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

#include <alpacacore/switch_driver.h>
#include <alpacacore/util/power_port_state_store.h>
#include <alpacacore/util/task_clock.h>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace alpacacore::vendor::skywatcher {

/**
 * @brief The kernel files the Sky-Watcher SynLink switch reads and writes (decision 0027, the sysfs PWM backend).
 *
 * The real one reads and writes sysfs attribute files; the test fake holds them in a map. Every call is short
 * kernel I/O (no device on a bus), made under the wrapper's I/O lock, never under a getter's lock.
 */
class SynlinkSysfs {
public:
    /// The file's content with trailing whitespace removed, or nullopt when it cannot be read.
    virtual std::optional<std::string> read(const std::string& path) = 0;
    /// Writes @p value to the attribute; false, after logging why, when the kernel refused it.
    virtual bool write(const std::string& path, const std::string& value) = 0;

protected:
    SynlinkSysfs() = default;
    SynlinkSysfs(const SynlinkSysfs&) = default;
    SynlinkSysfs& operator=(const SynlinkSysfs&) = default;
    ~SynlinkSysfs() = default;
};

/// Switch ids, in the order the device serves them.
enum class SynlinkPort : std::uint8_t {
    DewHeater1 = 0,  // port 11 (white, nearer the power input), PWM4 = pwmchip0
    DewHeater2 = 1,  // port 12 (black), PWM6 = pwmchip1
    InputVoltage = 2,
    AmbientTemperature = 3,  // the NTC jack, port 13
    SocTemperature = 4,
};
inline constexpr int kSynlinkPortCount = 5;

struct SynlinkSwitchConfig {
    /// The two heater channels' pwmchip directories, heater 1 first (metered on the unit 2026-12-20).
    std::array<std::string, 2> pwm_chips{"/sys/class/pwm/pwmchip0", "/sys/class/pwm/pwmchip1"};
    /// The RK3566 SARADC: channel 1 is the 12 V input, channel 2 the ambient NTC jack.
    std::string saradc = "/sys/bus/iio/devices/iio:device0";
    std::string thermal_zone = "/sys/class/thermal/thermal_zone0";
    std::array<std::string, 2> heater_names{"Dew Heater 1", "Dew Heater 2"};
    /// What the heaters do when the server starts (decision 0021): `powerOnState`.
    util::PowerOnState power_on_state = util::PowerOnState::Leave;
};

std::unique_ptr<SwitchDriver> create_synlink_switch(int device_number, const SynlinkSwitchConfig& config);

/// Test seam: as create_synlink_switch(), over a caller-owned sysfs and task clock.
std::unique_ptr<SwitchDriver> create_synlink_switch(int device_number, const SynlinkSwitchConfig& config,
                                                    SynlinkSysfs& sysfs, util::TaskClock& clock);

/// The NTC conversion the stock firmware uses (10 kOhm, beta 3950, 10-bit SARADC); nullopt for an open or shorted
/// jack (no probe fitted). Exposed for its unit test.
std::optional<double> synlink_ntc_celsius(int raw);

/// The 12 V input from SARADC channel 1: raw x scale (mV) x the board's 16.0376 divider. Exposed for its unit test.
double synlink_input_volts(int raw, double scale_mv);

}  // namespace alpacacore::vendor::skywatcher
