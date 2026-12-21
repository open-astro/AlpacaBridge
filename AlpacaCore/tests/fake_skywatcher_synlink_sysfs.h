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

#include <alpacacore/vendor/skywatcher/skywatcher_synlink_switch_driver.h>

#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace alpacacore::test {

// The SynLink's sysfs files in a map, with the kernel's PWM write rules (checked on 6.18.43): a period below the duty
// and a duty above the period are refused, and a write to export creates pwm0. Defaults are the unit's live values
// with the QHY probe in the sensor port (2026-12-20). Thread-safe: the driver's poll reads it on its own thread.
class FakeSynlinkSysfs final : public vendor::skywatcher::SynlinkSysfs {
public:
    FakeSynlinkSysfs() {
        set("/sys/bus/iio/devices/iio:device0/name", "fe720000.saradc");
        set("/sys/bus/iio/devices/iio:device0/in_voltage_scale", "1.757812500");
        set("/sys/bus/iio/devices/iio:device0/in_voltage1_raw", "453");
        set("/sys/bus/iio/devices/iio:device0/in_voltage2_raw", "550");
        set("/sys/class/thermal/thermal_zone0/type", "cpu-thermal");
        set("/sys/class/thermal/thermal_zone0/temp", "31875");
        for (const char* chip : {"/sys/class/pwm/pwmchip0", "/sys/class/pwm/pwmchip1"}) {
            export_pwm(chip);
        }
    }

    // A channel as the kernel leaves it after the first export since boot: disabled, polarity inversed.
    void export_pwm(const std::string& chip) {
        std::lock_guard<std::mutex> lock(mutex_);
        files_[chip + "/pwm0/enable"] = "0";
        files_[chip + "/pwm0/period"] = "0";
        files_[chip + "/pwm0/duty_cycle"] = "0";
        files_[chip + "/pwm0/polarity"] = "inversed";
    }

    void unexport_pwm(const std::string& chip) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const char* attr : {"enable", "period", "duty_cycle", "polarity"}) files_.erase(chip + "/pwm0/" + attr);
    }

    void set(const std::string& path, const std::string& value) {
        std::lock_guard<std::mutex> lock(mutex_);
        files_[path] = value;
    }

    void erase(const std::string& path) {
        std::lock_guard<std::mutex> lock(mutex_);
        files_.erase(path);
    }

    std::string get(const std::string& path) const {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = files_.find(path);
        return it == files_.end() ? std::string() : it->second;
    }

    // Every write the driver made, "path=value", in order.
    std::vector<std::string> writes() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return writes_;
    }

    void clear_writes() {
        std::lock_guard<std::mutex> lock(mutex_);
        writes_.clear();
    }

    // A path whose writes fail (EACCES on the unit without the udev rule).
    void refuse_writes_to(const std::string& path) {
        std::lock_guard<std::mutex> lock(mutex_);
        refused_.insert(path);
    }

    std::optional<std::string> read(const std::string& path) override {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = files_.find(path);
        if (it == files_.end()) return std::nullopt;
        return it->second;
    }

    bool write(const std::string& path, const std::string& value) override {
        std::unique_lock<std::mutex> lock(mutex_);
        writes_.push_back(path + "=" + value);
        if (refused_.count(path) != 0) return false;
        const auto slash = path.rfind('/');
        const std::string dir = path.substr(0, slash);
        const std::string attr = path.substr(slash + 1);
        if (attr == "export") {
            lock.unlock();
            export_pwm(dir);
            return true;
        }
        if (files_.find(path) == files_.end()) return false;
        if (attr == "period" && std::stoll(value) < std::stoll(files_[dir + "/duty_cycle"])) return false;
        if (attr == "duty_cycle" && std::stoll(value) > std::stoll(files_[dir + "/period"])) return false;
        files_[path] = value;
        return true;
    }

private:
    mutable std::mutex mutex_;
    std::map<std::string, std::string> files_;
    std::set<std::string> refused_;
    std::vector<std::string> writes_;
};

}  // namespace alpacacore::test
