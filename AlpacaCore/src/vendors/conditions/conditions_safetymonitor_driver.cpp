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

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/async_connectable.h>
#include <alpacacore/device_registry.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/conditions/conditions_safetymonitor_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace alpacacore::vendor::conditions {

namespace {

constexpr const char* kTag = "ConditionsSafety";

// Takes its copy by value and edits it in place: a local string built here would leave its exception-only cleanup on
// the closing brace, a line gcov counts and no test can run (#2894).
std::string normalize_action_name(std::string name) {
    name.erase(std::remove_if(name.begin(), name.end(), [](unsigned char ch) { return !std::isalnum(ch); }),
               name.end());
    for (char& ch : name) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return name;
}

std::string fmt(double v, const char* f = "%.1f") {
    char buf[32];
    std::snprintf(buf, sizeof(buf), f, v);
    return buf;
}

std::string device_label(int n) { return "ObservingConditions " + std::to_string(n); }

// One sensor read from a source. `value` is empty when the source gave none: `missing` then says why (it has no such
// sensor, PropertyNotImplemented; or no value now, ValueNotSet or not a number), or `daylight` is set (a cloud cover
// measured at night only). `error` is set when the read failed any other way: that is unsafe.
struct SensorRead {
    std::optional<double> value{};
    std::string error{};
    std::string missing{};
    bool no_sensor = false;
    bool daylight = false;
};

// Fills @p r, taken by value, as normalize_action_name() takes its copy: a local here would leave its exception-only
// cleanup on the closing brace (#2894).
template <typename Fn>
SensorRead read_sensor(Fn&& fn, SensorRead r = {}) {
    try {
        const double v = fn();
        if (std::isfinite(v)) {
            r.value = v;
        } else {
            r.missing = "not a number";
        }
    } catch (const CloudCoverDaylight&) {
        r.daylight = true;
    } catch (const AlpacaException& e) {
        r.no_sensor = e.error_code() == AlpacaError::PropertyNotImplemented;
        (r.no_sensor || e.error_code() == AlpacaError::ValueNotSet ? r.missing : r.error) = e.what();
    } catch (const std::exception& e) {
        r.error = e.what();
    }
    return r;
}

// What the sources say right now: the failed rules, and the cloud reading that held (for the status text).
struct Findings {
    std::vector<std::string> unsafe;
    std::string clouds;
};

class ConditionsSafetyMonitorDriver final : public SafetyMonitorDriver, protected alpacacore::AsyncConnectable {
public:
    ALPACA_EXPOSE_CONNECT_ERROR()

    ConditionsSafetyMonitorDriver(int device_number, ConditionsSafetyConfig config, ConditionsSource source,
                                  util::TaskClock& clock)
        : AsyncConnectable(kTag),
          device_number_(device_number),
          config_(config),
          source_(source ? std::move(source) : ConditionsSource(registered_observingconditions)),
          clock_(clock),
          poll_op_("Conditions safety poll", poll_generation_, clock) {
        seams_.poll_spawn.bind(poll_op_);
    }

    ~ConditionsSafetyMonitorDriver() override {
        shutdown_connection();  // first: joins the connection task before the members it touches go
        poll_op_.cancel_all_and_join();
    }

    int get_device_number() const override { return device_number_; }
    std::string get_name() const override { return "AlpacaBridge Conditions Safety"; }
    DeviceType get_device_type() const override { return DeviceType::SafetyMonitor; }
    std::string fallback_unique_id() const override { return "CONDITIONS_SAFETY_" + std::to_string(device_number_); }
    std::string get_description() const override {
        // One expression, no local: a local would leave its exception-only cleanup on the closing brace (#2894).
        return "Safety rules over " + device_label(config_.weather_device) +
               (config_.cloud_device >= 0 ? " and " + std::to_string(config_.cloud_device) + " (clouds)"
                                          : std::string());
    }
    std::string get_driver_info() const override { return "AlpacaCore Conditions SafetyMonitor Driver"; }
    std::string get_driver_version() const override { return alpacacore::kVersion; }
    int get_interface_version() const override { return 3; }

    bool get_connected() const override { return connected_.load(); }
    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        std::lock_guard<std::mutex> transition(transition_mutex_);
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) return;
        if (connected && consume_pending_disconnect(connected_.load())) return;
        if (connected == connected_.load()) return;
        if (!connected) {
            // Decision 0006 rule 4: joined without mutex_ held (only transition_mutex_, which the body never takes),
            // so the poll can finish its apply first.
            poll_op_.cancel_all_and_join();
            connected_.store(false);
            std::lock_guard<std::mutex> lock(mutex_);
            // After Connected turns false: a read still in flight (an IsSafe or a status) has a lower number and is
            // dropped, and one that takes a number after this one finds the monitor disconnected.
            applied_read_ = next_read_.fetch_add(1);
            ok_since_.reset();
            safe_ = false;
            reasons_ = "not connected";
            return;
        }
        if (config_.weather_device < 0) {
            throw AlpacaException("Conditions safety: set the weather device (an ObservingConditions device number)",
                                  AlpacaError::NotConnected);
        }
        // Every source must be there and connected once: a wrong device number is a failed connect, not a silent
        // "unsafe" (the sources' own connect errors name what is wrong with them).
        connect_source(config_.weather_device);
        if (config_.cloud_device >= 0) connect_source(config_.cloud_device);
        const std::uint64_t read = next_read_.fetch_add(1);
        const Findings findings = read_sources();
        // Decision 0006 rule 1: the poll is a slot body, started without mutex_ held (rule 4; only transition_mutex_,
        // which the body never takes). Started before the verdict is applied and before Connected turns true, so a
        // start the slot refuses changes nothing: the monitor stays disconnected and "not connected". The connect has
        // just read the sources, so the body waits one interval before its first read; its first number is so taken
        // after the connect's, and its findings never land before the connect's verdict (with a poll_interval above 0).
        poll_op_.start([this](util::OperationContext& ctx) {
            while (ctx.wait_for(config_.poll_interval)) poll();
        });
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ok_since_.reset();
            safe_ = false;
            apply_locked(read, findings);
        }
        connected_.store(true);
        ALPACA_LOG_INFO(kTag, "Connected; " + get_description());
    }

    bool get_is_safe() const override {
        // The number first, then the Connected check: a Disconnect stores false before it takes its number, so a read
        // numbered after the Disconnect's sees false here, and one numbered before it is dropped by apply_locked().
        const std::uint64_t read = next_read_.fetch_add(1);
        if (!connected_.load()) {
            throw AlpacaException("Conditions safety monitor is not connected", AlpacaError::NotConnected);
        }
        const Findings findings = read_sources();  // the sources' cached readings; no device I/O
        std::lock_guard<std::mutex> lock(mutex_);
        apply_locked(read, findings);
        return safe_;
    }

    // "Status": why IsSafe is what it is, for the operator.
    std::vector<std::string> get_supported_actions() const override { return {"status"}; }
    std::string action(std::string_view name, std::string_view) override {
        if (normalize_action_name(std::string(name)) != "status") {
            throw AlpacaException("Action not supported: " + std::string(name), AlpacaError::ActionNotImplemented);
        }
        const std::uint64_t read = next_read_.fetch_add(1);  // before the Connected check, as in get_is_safe()
        if (!connected_.load()) throw AlpacaException("Conditions safety not connected", AlpacaError::NotConnected);
        const Findings findings = read_sources();
        std::lock_guard<std::mutex> lock(mutex_);
        apply_locked(read, findings);
        return std::string(safe_ ? "safe" : "unsafe") + ": " + reasons_;
    }
    bool can_action(std::string_view name) const override {
        return normalize_action_name(std::string(name)) == "status";
    }

    std::string command_blind(std::string_view, bool) override {
        throw AlpacaException("Command not supported", AlpacaError::MethodNotImplemented);
    }
    bool command_bool(std::string_view, bool) override {
        throw AlpacaException("Command not supported", AlpacaError::MethodNotImplemented);
    }
    std::string command_string(std::string_view, bool) override {
        throw AlpacaException("Command not supported", AlpacaError::MethodNotImplemented);
    }

    // The test seams, for seams_for_testing().
    ConditionsSafetyMonitorSeams& seams() { return seams_; }

private:
    // Connects source @p n when it is not connected, on the client's Connect of this monitor only. A missing or failing
    // source throws NotConnected.
    void connect_source(int n) const {
        const auto device = source_(n);
        if (!device) {
            throw AlpacaException("Conditions safety: no " + device_label(n) + " is registered",
                                  AlpacaError::NotConnected);
        }
        if (device->get_connected()) return;
        try {
            device->set_connected(true);
            ALPACA_LOG_INFO(kTag, "Connected " + device_label(n));
        } catch (const std::exception& e) {
            throw AlpacaException("Conditions safety: " + device_label(n) + " did not connect: " + e.what(),
                                  AlpacaError::NotConnected);
        }
    }

    // The poll slot's body, once per poll_interval on the task clock: moves the verdict and the hold-off while no
    // client reads IsSafe. It never connects a source: a source that dropped stays unsafe until a client connects it,
    // or this monitor again (decision 0009 rule 4). A Disconnect joins it before it resets the verdict, so a read it
    // finishes after the cancel is overwritten.
    void poll() {
        const std::uint64_t read = next_read_.fetch_add(1);
        const Findings findings = read_sources();
        std::lock_guard<std::mutex> lock(mutex_);
        apply_locked(read, findings);
    }

    // Reads the sources' getters, which answer from their own caches. No lock of this driver is held.
    Findings read_sources() const {
        Findings f;
        const int wn = config_.weather_device;
        const auto weather = source_(wn);
        bool weather_ok = false;
        if (!weather) {
            f.unsafe.push_back("no " + device_label(wn) + " registered");
        } else if (!weather->get_connected()) {
            f.unsafe.push_back(device_label(wn) + " not connected");
        } else {
            const SensorRead age = read_sensor([&] { return weather->get_time_since_last_update(""); });
            if (!age.value || *age.value < 0.0 ||
                *age.value > std::chrono::duration<double>(config_.max_weather_age).count()) {
                f.unsafe.push_back("no recent reading from " + device_label(wn) +
                                   (age.error.empty() ? std::string() : " (" + age.error + ")"));
            } else {
                weather_ok = true;
                check(f, wn, "rain", " mm/h", "%.2f", read_sensor([&] { return weather->get_rain_rate(); }), 0.0);
                check(f, wn, "wind", " m/s", "%.1f", read_sensor([&] { return weather->get_wind_speed(); }),
                      config_.max_wind_speed);
                check(f, wn, "gusts", " m/s", "%.1f", read_sensor([&] { return weather->get_wind_gust(); }),
                      config_.max_wind_gust);
                check(f, wn, "humidity", " %", "%.0f", read_sensor([&] { return weather->get_humidity(); }),
                      config_.max_humidity);
            }
        }

        // Clouds: every source that has a value counts and the cloudiest decides. An allsky camera that an overlay or
        // hot pixels fool reads too few clouds, and so can a weather service: neither may overrule the other toward
        // "clear". A cloud device that measures at night only has no rule by day; the weather device's cover then
        // decides alone. Any other cloud device without a value is unsafe: a camera that froze, that has no frame yet
        // or that has no such sensor says nothing of the sky, and the weather device's cover does not stand in for it.
        std::optional<double> cover;
        int cover_from = -1;
        const int cn = config_.cloud_device;
        if (cn >= 0) {
            const auto cloud = source_(cn);
            if (!cloud) {
                f.unsafe.push_back("no " + device_label(cn) + " registered");
            } else if (!cloud->get_connected()) {
                f.unsafe.push_back(device_label(cn) + " not connected");
            } else {
                // The age first: a frame that lands between the two reads must not lend its age to the older cover.
                const SensorRead age = read_sensor([&] { return cloud->get_time_since_last_update("CloudCover"); });
                const SensorRead r = read_sensor([&] { return cloud->get_cloud_cover(); });
                if (!r.error.empty()) {
                    f.unsafe.push_back("clouds from " + device_label(cn) + ": " + r.error);
                } else if (!r.value && !r.daylight) {
                    f.unsafe.push_back("no cloud reading from " + device_label(cn) + ": " + r.missing);
                } else if (r.value) {
                    if (!age.value || *age.value < 0.0 ||
                        *age.value > std::chrono::duration<double>(config_.max_cloud_age).count()) {
                        f.unsafe.push_back("no recent cloud reading from " + device_label(cn));
                    } else {
                        cover = r.value;
                        cover_from = cn;
                    }
                }
            }
        }
        std::vector<std::pair<int, SensorRead>> covers;
        if (cover) covers.emplace_back(cover_from, SensorRead{cover});
        if (weather_ok) {
            const SensorRead r = read_sensor([&] { return weather->get_cloud_cover(); });
            // A weather station without the sensor has no cloud rule; one that has it and gives no value is unsafe,
            // unless the cloud device has just measured the sky.
            if (!cover && !r.missing.empty() && !r.no_sensor) {
                f.unsafe.push_back("no cloud reading from " + device_label(wn) + ": " + r.missing);
            }
            covers.emplace_back(wn, r);
        }
        const std::pair<int, SensorRead>* worst = nullptr;
        double worst_cover = 0.0;
        for (const auto& c : covers) {
            const std::optional<double>& value = c.second.value;
            if (!c.second.error.empty()) {
                check(f, c.first, "clouds", " %", "%.0f", c.second, config_.max_cloud_cover);
            } else if (value && (worst == nullptr || *value > worst_cover)) {
                worst = &c;
                worst_cover = *value;
            }
        }
        if (worst != nullptr) {
            check(f, worst->first, "clouds", " %", "%.0f", worst->second, config_.max_cloud_cover, &f.clouds);
            for (const auto& c : covers) {  // the status text names the other reading too
                if (&c != worst && c.second.value && !f.clouds.empty()) {
                    f.clouds += "; " + device_label(c.first) + ": " + fmt(*c.second.value, "%.0f") + " %";
                }
            }
        }
        return f;
    }

    // One rule: unsafe when the read failed or its value is above @p limit. A value within the limit is written to
    // @p held when given (the clouds, for the status text).
    static void check(Findings& f, int n, const char* what, const char* unit, const char* format, const SensorRead& r,
                      double limit, std::string* held = nullptr) {
        if (!r.error.empty()) {
            f.unsafe.push_back(std::string(what) + " from " + device_label(n) + ": " + r.error);
            return;
        }
        if (!r.value) return;
        const std::string text = std::string(what) + " " + fmt(*r.value, format) + unit + " (" + device_label(n) + ")";
        if (*r.value > limit) {
            f.unsafe.push_back(text);
        } else if (held != nullptr) {
            *held = text;
        }
    }

    // Caller holds mutex_. Applies the findings of read @p read and moves the hold-off, measured on the task clock
    // (decision 0005): a step of the wall clock neither ends it early nor makes it negative. IsSafe, the status action
    // and the poll each number their read before it starts and apply after it ends, so two can finish out of order:
    // findings older than the last applied ones are dropped, so an all-clear read before a newer unsafe one never
    // replaces it (with a hold-off of 0 it would turn the monitor safe at once).
    void apply_locked(std::uint64_t read, const Findings& f) const {
        if (read < applied_read_) return;
        applied_read_ = read;
        const auto now = clock_.now();
        const bool was_safe = safe_;
        if (!f.unsafe.empty()) {
            ok_since_.reset();
            safe_ = false;
            reasons_.clear();
            for (const auto& u : f.unsafe) reasons_ += (reasons_.empty() ? "" : ", ") + u;
        } else {
            if (!ok_since_) ok_since_ = now;
            const auto held = now - *ok_since_;
            safe_ = held >= config_.hold_off;
            reasons_ =
                (f.clouds.empty() ? std::string("conditions fine") : f.clouds) +
                (safe_ ? std::string()
                       : ", hold-off " +
                             std::to_string(
                                 std::chrono::duration_cast<std::chrono::seconds>(config_.hold_off - held).count()) +
                             " s left");
        }
        if (was_safe != safe_) {
            ALPACA_LOG_INFO(kTag, std::string(safe_ ? "Safe: " : "Unsafe: ") + reasons_);
        }
    }

    int device_number_;
    ConditionsSafetyMonitorSeams seams_;  // test seams, bound in the constructor; empty in production
    ConditionsSafetyConfig config_;
    ConditionsSource source_;
    util::TaskClock& clock_;  // the hold-off; the poll waits on it through poll_op_
    std::atomic<bool> connected_{false};
    std::mutex transition_mutex_;

    mutable std::mutex mutex_;  // leaf: the verdict only; never held across a source read
    mutable std::atomic<std::uint64_t> next_read_{1};  // the number the next read of the sources takes
    mutable std::uint64_t applied_read_ = 0;           // the newest read applied (or a Disconnect's); under mutex_
    mutable std::optional<util::TaskClock::clock::time_point> ok_since_;
    mutable bool safe_ = false;
    mutable std::string reasons_ = "not connected";
    // Last, so the slot is destroyed (and its body joined) before anything the body touches.
    util::OperationGeneration poll_generation_;
    util::AsyncOperation poll_op_;
};

}  // namespace

std::shared_ptr<ObservingConditionsDriver> registered_observingconditions(int device_number) {
    return std::dynamic_pointer_cast<ObservingConditionsDriver>(
        management::DeviceRegistry::instance().get_device(DeviceType::ObservingConditions, device_number));
}

std::unique_ptr<SafetyMonitorDriver> create_conditions_safetymonitor(int device_number,
                                                                     const ConditionsSafetyConfig& config,
                                                                     ConditionsSource source) {
    return create_conditions_safetymonitor(device_number, config, std::move(source), util::default_task_clock());
}

std::unique_ptr<SafetyMonitorDriver> create_conditions_safetymonitor(int device_number,
                                                                     const ConditionsSafetyConfig& config,
                                                                     ConditionsSource source, util::TaskClock& clock) {
    return std::make_unique<ConditionsSafetyMonitorDriver>(device_number, config, std::move(source), clock);
}

ConditionsSafetyMonitorSeams& seams_for_testing(SafetyMonitorDriver& driver) {
    return dynamic_cast<ConditionsSafetyMonitorDriver&>(driver).seams();
}

}  // namespace alpacacore::vendor::conditions
