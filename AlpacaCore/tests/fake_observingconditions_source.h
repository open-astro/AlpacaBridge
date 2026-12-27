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

// A scripted ObservingConditions device for the conditions safety monitor's tests: the source it
// reads. Each sensor answers a value, or throws a set Alpaca code (PropertyNotImplemented by default,
// as a real device answers for a sensor it does not have). TimeSinceLastUpdate answers a set age.
// Thread-safe: the monitor's poll thread reads it while a case changes it.
//
// KNOWN PARITY GAPS (with OpenWeather, WeeWX and the allsky camera):
// - Every sensor shares one age; a real device times each sensor (OpenWeather by the observation).
// - set_connected(true) answers at once; a real one fetches first (up to the HTTP timeout).

#include <alpacacore/observingconditions_driver.h>
#include <alpacacore/util/error_handling.h>

#include <atomic>
#include <functional>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>

namespace alpacacore::test {

class FakeObservingConditionsSource final : public ObservingConditionsDriver {
public:
    explicit FakeObservingConditionsSource(int device_number = 0) : device_number_(device_number) {}

    // Scripting.
    void set(const std::string& sensor, double value) {
        std::lock_guard<std::mutex> lock(mutex_);
        sensors_[sensor] = value;
    }
    void fail(const std::string& sensor, int alpaca_code) {
        std::lock_guard<std::mutex> lock(mutex_);
        sensors_[sensor] = alpaca_code;
    }
    // A failure that is not an AlpacaException (a std::exception from deeper in a driver).
    void fail_std(const std::string& sensor, const std::string& message) {
        std::lock_guard<std::mutex> lock(mutex_);
        sensors_[sensor] = message;
    }
    // By day a source that measures clouds at night only has no CloudCover (CloudCoverDaylight).
    void set_daylight() {
        std::lock_guard<std::mutex> lock(mutex_);
        sensors_["cloudcover"] = Daylight{};
    }
    void set_age(double seconds) {
        std::lock_guard<std::mutex> lock(mutex_);
        age_s_ = seconds;
    }
    void set_connect_fails(bool fails) { connect_fails_.store(fails); }
    // Runs before each sensor read, outside the fake's lock (a case parks a read here). Safe to set or clear while
    // reads run: each read calls a copy.
    void set_read_hook(std::function<void(const std::string& sensor)> hook) {
        std::lock_guard<std::mutex> lock(hook_mutex_);
        read_hook_ = std::move(hook);
    }
    void drop() { connected_.store(false); }
    int connects() const { return connects_.load(); }
    int connect_attempts() const { return connect_attempts_.load(); }
    int connected_reads() const { return connected_reads_.load(); }  // Connected reads: one per poll at least

    int get_device_number() const override { return device_number_; }
    std::string get_name() const override { return "Fake ObservingConditions"; }
    DeviceType get_device_type() const override { return DeviceType::ObservingConditions; }
    std::string fallback_unique_id() const override { return "FAKE_OC_" + std::to_string(device_number_); }
    std::string get_description() const override { return "scripted source"; }
    std::string get_driver_info() const override { return "fake"; }
    std::string get_driver_version() const override { return "0"; }
    int get_interface_version() const override { return 2; }
    bool get_connected() const override {
        connected_reads_.fetch_add(1);
        return connected_.load();
    }
    void set_connected(bool connected) override {
        if (connected) connect_attempts_.fetch_add(1);
        if (connected && connect_fails_.load()) {
            throw AlpacaException("fake source offline", AlpacaError::DriverException);
        }
        if (connected) connects_.fetch_add(1);
        connected_.store(connected);
    }

    double get_average_period() const override { return 0.0; }
    void set_average_period(double) override {}
    double get_cloud_cover() const override { return read("cloudcover"); }
    double get_dew_point() const override { return read("dewpoint"); }
    double get_humidity() const override { return read("humidity"); }
    double get_pressure() const override { return read("pressure"); }
    double get_rain_rate() const override { return read("rainrate"); }
    double get_sky_brightness() const override { return read("skybrightness"); }
    double get_sky_quality() const override { return read("skyquality"); }
    double get_sky_temperature() const override { return read("skytemperature"); }
    double get_star_fwhm() const override { return read("starfwhm"); }
    double get_temperature() const override { return read("temperature"); }
    double get_wind_direction() const override { return read("winddirection"); }
    double get_wind_gust() const override { return read("windgust"); }
    double get_wind_speed() const override { return read("windspeed"); }
    double get_time_since_last_update(std::string_view) const override {
        require_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        return age_s_;
    }
    std::string get_sensor_description(std::string_view) const override { return "fake"; }
    void refresh() override {}

private:
    struct Daylight {};

    void require_connected() const {
        if (!connected_.load()) throw AlpacaException("fake source not connected", AlpacaError::NotConnected);
    }
    double read(const std::string& sensor) const {
        std::function<void(const std::string&)> hook;
        {
            std::lock_guard<std::mutex> lock(hook_mutex_);
            hook = read_hook_;
        }
        if (hook) hook(sensor);
        require_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = sensors_.find(sensor);
        if (it == sensors_.end())
            throw AlpacaException(sensor + " not implemented", AlpacaError::PropertyNotImplemented);
        if (const auto* code = std::get_if<int>(&it->second))
            throw AlpacaException(sensor + " scripted failure", *code);
        if (std::holds_alternative<Daylight>(it->second)) throw CloudCoverDaylight(sensor + " only at night");
        if (const auto* message = std::get_if<std::string>(&it->second)) throw std::runtime_error(*message);
        return std::get<double>(it->second);
    }

    int device_number_;
    std::atomic<bool> connected_{false};
    std::atomic<bool> connect_fails_{false};
    std::atomic<int> connects_{0};
    std::atomic<int> connect_attempts_{0};
    mutable std::atomic<int> connected_reads_{0};
    mutable std::mutex hook_mutex_;  // guards read_hook_ only
    std::function<void(const std::string&)> read_hook_;
    mutable std::mutex mutex_;
    std::map<std::string, std::variant<double, int, std::string, Daylight>> sensors_;
    double age_s_ = 60.0;
};

}  // namespace alpacacore::test
