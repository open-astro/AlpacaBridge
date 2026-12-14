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

#include <alpacacore/async_connectable.h>
#include <alpacacore/util/device_name.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_epoch.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/thermal_camera_choice.h>
#include <alpacacore/util/ttl_status_cache.h>
#include <alpacacore/vendor/playerone/playerone_sdk_wrapper.h>
#include <alpacacore/vendor/playerone/playerone_switch_driver.h>
#include <alpacacore/version.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

namespace alpacacore::vendor::playerone {

namespace {

// A camera exposes at most a dew heater and a fan. Used as the switch-ID
// bound while disconnected, before the per-model element list is probed.
constexpr int kMaxThermalElements = 2;

enum class ThermalElementKind : std::uint8_t { DewHeater, Fan };

struct ThermalElement {
    ThermalElementKind kind{};
    std::string name;
    std::string description;
    bool writable{};
    long min_value{};
    long max_value{};
};

constexpr util::ThermalSwitchLabels kThermalLabels{"Player One", "dew heater or fan"};

// The thermal seam over the camera SDK seam: production passes the process-wide
// wrapper, a test either a FakePlayerOneSDK or its own PlayerOneThermalSdk.
class ThermalSdkOverCameraSdk final : public PlayerOneThermalSdk {
public:
    explicit ThermalSdkOverCameraSdk(PlayerOneSDK& sdk) : sdk_(sdk) {}
    static ThermalSdkOverCameraSdk& production() {
        static ThermalSdkOverCameraSdk sdk(PlayerOneSDKWrapper::instance());
        return sdk;
    }
    std::vector<PlayerOneCameraInfo> enumerate_cameras() override { return sdk_.enumerate_cameras(); }
    void open_camera(int id) override { sdk_.open_camera(id); }
    void init_camera(int id) override { sdk_.init_camera(id); }
    void close_camera(int id) override { sdk_.close_camera(id); }
    PlayerOneConfigCaps probe_config_caps(int id) override { return sdk_.probe_config_caps(id); }
    int get_heater_power_percent(int id) override { return sdk_.get_heater_power_percent(id); }
    int get_fan_power_percent(int id) override { return sdk_.get_fan_power_percent(id); }
    void set_heater_power_percent(int id, int p) override { sdk_.set_heater_power_percent(id, p); }
    void set_fan_power_percent(int id, int p) override { sdk_.set_fan_power_percent(id, p); }
    double get_temperature_c(int id) override { return sdk_.get_temperature_c(id); }

private:
    PlayerOneSDK& sdk_;
};

// One refill reads every element's power, so DeviceState costs one burst.
struct ThermalStatus {
    std::array<int, kMaxThermalElements> values{};
    bool closed{};  // a disconnect won the I/O lock first: not a device frame, never a link fault
};

constexpr std::chrono::milliseconds kStatusTtl{100};

// A pulled camera answers POA_TEMPERATURE with -300 and POA_OK (rig, #2717); no real reading is this cold.
constexpr double kAbsoluteZeroC = -273.15;

// Issue #3639: whether the camera answers the temperature read the refill uses as its device check. Asked once at
// connect; a camera that refuses it, or reads below absolute zero already, is read without the check, so its refusal
// is never taken for a pulled cable.
bool temperature_check_usable(PlayerOneThermalSdk& sdk, int camera_id) {
    try {
        const double celsius = sdk.get_temperature_c(camera_id);
        if (celsius >= kAbsoluteZeroC) {
            return true;
        }
        ALPACA_LOG_INFO("PlayerOne", "Thermal switch: the camera read " + std::to_string(celsius) +
                                         " C at connect; a pulled cable is found only by a failed read");
    } catch (const std::exception& e) {
        ALPACA_LOG_INFO("PlayerOne",
                        std::string("Thermal switch: the camera refused the temperature read at connect (") + e.what() +
                            "); a pulled cable is found only by a failed read");
    }
    return false;
}

// The index is the position in enumerate_cameras(), which is what cameraIndex
// has always meant; the serial comes from the enumeration (POACameraProperties::SN).
// The heater and fan controls are only visible on an open camera, so each
// cooled camera is opened through the ref-counted wrapper (a camera the camera
// driver holds stays open) and probed; an uncooled one is listed without them.
std::vector<util::ThermalCameraCandidate> thermal_candidates(PlayerOneThermalSdk& sdk,
                                                             const std::vector<PlayerOneCameraInfo>& cameras) {
    std::vector<util::ThermalCameraCandidate> candidates;
    candidates.reserve(cameras.size());
    for (std::size_t i = 0; i < cameras.size(); ++i) {
        const auto& info = cameras[i];
        util::ThermalCameraCandidate candidate;
        candidate.index = static_cast<int>(i);
        candidate.name = info.name;
        candidate.serial = info.serial_number;
        if (info.has_cooler) {
            try {
                sdk.open_camera(info.camera_id);
                try {
                    sdk.init_camera(info.camera_id);
                    const auto caps = sdk.probe_config_caps(info.camera_id);
                    candidate.has_thermal = caps.has_heater_power || caps.has_fan_power;
                } catch (const std::exception& e) {
                    ALPACA_LOG_DEBUG("PlayerOne", "Thermal listing of " + info.name + ": " + e.what());
                }
                sdk.close_camera(info.camera_id);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("PlayerOne", "Thermal listing could not open " + info.name + ": " + e.what());
            }
        }
        candidates.push_back(std::move(candidate));
    }
    return candidates;
}

}  // namespace

class PlayerOneSwitchDriver : public SwitchDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    // Decision 0009 rule 5: the one fault text. While lost, the loss reason, kept until the next Connect or
    // Disconnect; otherwise the status cache's latched fault, empty while healthy.
    std::string get_link_fault() const override {
        if (std::string reason = link_.reason(); !reason.empty()) {
            return reason;
        }
        return status_cache_.fault();
    }

    // camera_index: an enumeration index, or util::kAutoThermalCamera for the one
    // camera with a heater or fan. bound_serial, when set, names the camera and wins.
    // owned_sdk, when set, is the adapter `sdk` refers to; the driver keeps it alive.
    PlayerOneSwitchDriver(int device_number, int camera_index, std::string bound_serial, PlayerOneThermalSdk& sdk,
                          util::TaskClock& clock, std::unique_ptr<ThermalSdkOverCameraSdk> owned_sdk = nullptr)
        : AsyncConnectable("PlayerOne"),
          owned_sdk_(std::move(owned_sdk)),
          sdk_(sdk),
          clock_(clock),
          device_number_(device_number),
          camera_index_(camera_index),
          bound_serial_(std::move(bound_serial)),
          camera_name_("Player One Camera"),
          // The TTL and the fault stamp read the injected clock (decision 0005), so a test ages both with advance().
          status_cache_("Player One thermal switch", kStatusTtl, 3, "PlayerOne", clock) {}

    ~PlayerOneSwitchDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        if (link_.is_open()) {
            try {
                // Qualified: virtual dispatch is gone in a destructor anyway;
                // saying so explicitly keeps clang-analyzer's VirtualCall happy.
                PlayerOneSwitchDriver::set_connected(false);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("PlayerOne", "Error during switch destruction: " + std::string(e.what()));
            }
        }
    }

    int get_device_number() const override { return device_number_; }

    // Camera model + function (decision 0024), so two cameras' switches are told apart; "Player One Thermal Switch"
    // until a connect names the camera.
    std::string get_name() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (camera_name_ == "Player One Camera") return "Player One Thermal Switch";
        return util::branded_name("Player One", camera_name_) + " Thermal Switch";
    }

    DeviceType get_device_type() const override { return DeviceType::Switch; }

    std::string fallback_unique_id() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!serial_number_.empty()) {
            return "PLAYERONE_SW_SN_" + serial_number_;
        }
        return "PLAYERONE_SW_" + std::to_string(device_number_);
    }

    std::string get_description() const override { return "Player One camera dew heater and fan switch"; }

    std::string get_driver_info() const override { return "AlpacaCore Player One Thermal Switch"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    int get_interface_version() const override { return 3; }

    bool get_connected() const override { return util::LostLinkLatch::is_open(link_.load()); }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        // transition_mutex_ spans the whole call and no getter takes it: the connect handshake
        // below runs under it and the I/O lock, never under mutex_ (decision 0016).
        std::lock_guard<std::mutex> transition(transition_mutex_);
        // Base gates BEFORE the idempotency check: a sync disconnect during an
        // in-flight connect looks idempotent (both sides see disconnected) and
        // would be silently dropped without the record; a connect must honor a
        // newer pending disconnect by staying down.
        if (!connected && record_disconnect_if_connect_in_flight(link_.is_open())) {
            return;
        }
        if (connected && consume_pending_disconnect(link_.is_open())) {
            return;
        }
        // A Disconnect of a lost link (Connected already reads false) still runs: it drops the kept loss reason
        // (decision 0009 rule 5).
        if (connected == link_.is_open() && (connected || link_.reason().empty())) {
            return;
        }

        auto& sdk = sdk_;
        if (connected) {
            // A new epoch first, the loss reason cleared with it (decision 0009 rule 5): a read that captured the
            // old link can no longer drop this one. The relink consumes the loss stamp (rule 3).
            (void)link_.begin_connect();
            {
                std::lock_guard<std::mutex> io(io_mutex_);
                const auto cameras = sdk.enumerate_cameras();
                const auto candidates = thermal_candidates(sdk, cameras);
                util::ThermalCameraRequest request;
                request.camera_index = camera_index_;
                request.serial = bound_serial_;
                const auto choice = util::choose_thermal_camera(request, candidates, kThermalLabels);
                if (!choice.chosen.has_value()) {
                    ALPACA_LOG_WARN("PlayerOne", choice.refusal);
                    throw AlpacaException(choice.refusal, choice.error_code);
                }
                const auto& info = cameras[choice.chosen.value()];
                const auto& bound = candidates[choice.chosen.value()];

                sdk.open_camera(info.camera_id);
                try {
                    sdk.init_camera(info.camera_id);
                    auto elements = build_elements(sdk.probe_config_caps(info.camera_id), bound, candidates);
                    const bool temperature_check = temperature_check_usable(sdk, info.camera_id);
                    // The short state lock publishes identity and the element list at the end of connect.
                    std::lock_guard<std::mutex> lock(mutex_);
                    camera_id_ = info.camera_id;
                    camera_name_ = info.name;
                    serial_number_ = info.serial_number;
                    elements_ = std::move(elements);
                    temperature_check_ = temperature_check;
                } catch (...) {
                    sdk.close_camera(info.camera_id);
                    throw;
                }
            }
            // After the I/O lock is released: the cache lock is taken before it, never inside it.
            status_cache_.reset();
            link_.publish_open();
            return;
        }

        // Clear driver state and publish disconnected BEFORE the SDK close so
        // a racing operational call fails fast at ensure_connected() instead
        // of hitting a just-closed camera - same fix as the ZWO dew-heater
        // switch, per the driver-lifecycle.instructions.md disconnect rule.
        link_.begin_disconnect();  // the loss stamp stays for the next Connect (decision 0009 Alternative E)
        int close_id = -1;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            close_id = camera_id_;
            camera_id_ = -1;
            elements_.clear();
        }
        status_cache_.reset();
        if (close_id >= 0) {
            // Waits for an exchange in flight: the camera is never closed under one.
            std::lock_guard<std::mutex> io(io_mutex_);
            sdk.close_camera(close_id);
        }
    }

    int get_max_switch() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!link_.is_open()) {
            return kMaxThermalElements;
        }
        return static_cast<int>(elements_.size());
    }

    bool get_can_write(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        return element_copy(id).writable;
    }

    bool get_can_async(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        return false;
    }

    bool get_switch(int id) const override {
        double value = get_switch_value(id);
        return value > get_min_switch_value(id);
    }

    void set_switch(int id, bool state) override {
        double value = state ? get_max_switch_value(id) : get_min_switch_value(id);
        set_switch_value(id, value);
    }

    void set_async(int id, bool /*state*/) override {
        validate_switch_id(id);
        ensure_connected();
        throw AlpacaException("Async switch control not supported", AlpacaError::NotImplemented);
    }

    double get_switch_value(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        // The session this read belongs to: a staleness loss below drops only this one, never a link a Connect
        // opened since.
        const auto captured = link_.load();
        ThermalStatus status;
        try {
            status = fetch_status();
        } catch (const std::exception&) {
            if (read_gap_hook_) read_gap_hook_();  // test seam: set_read_gap_hook_for_testing(), no lock held
            // Decision 0009 rule 2(b), issue #3253: a fault that has stood past the staleness bound is a lost link,
            // found here by the next failed read (the driver has no poll of its own).
            {
                std::lock_guard<std::mutex> io(io_mutex_);
                lose_link_if_fault_stale_locked(captured);
            }
            if (!link_.reason().empty()) {
                throw_closed("Camera ID not available");  // lost, here or by another caller: NotConnected
            }
            throw;
        }
        if (status.closed) {
            throw_closed("Camera ID not available");
        }
        return static_cast<double>(status.values[static_cast<std::size_t>(id)]);
    }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_.consume_lost_at();
    }

    void set_read_gap_hook_for_testing(std::function<void()> hook) { read_gap_hook_ = std::move(hook); }

    void set_switch_value(int id, double value) override {
        validate_switch_id(id);
        ensure_connected();
        const auto element = element_copy(id);
        if (!element.writable) {
            throw AlpacaException(element.name + " is read-only", AlpacaError::InvalidOperation);
        }
        // std::lround on NaN/Inf is undefined behaviour; reject non-finite
        // values from the HTTP API as InvalidValue first.
        if (!std::isfinite(value)) {
            throw AlpacaException(element.name + " value must be a finite number", AlpacaError::InvalidValue);
        }
        long value_long = std::lround(value);
        if (value_long < element.min_value || value_long > element.max_value) {
            throw AlpacaException(element.name + " value out of range", AlpacaError::InvalidValue);
        }
        {
            std::lock_guard<std::mutex> io(io_mutex_);
            const auto captured = link_.load();
            // Read under the I/O lock: a disconnect that closed the camera first leaves -1 and throws.
            const int camera_id = camera_id_copy();
            try {
                if (element.kind == ThermalElementKind::DewHeater) {
                    sdk_.set_heater_power_percent(camera_id, static_cast<int>(value_long));
                } else {
                    sdk_.set_fan_power_percent(camera_id, static_cast<int>(value_long));
                }
            } catch (const AlpacaException& e) {
                if (!util::is_link_loss(e)) {
                    throw;
                }
                // Decision 0009 rule 2a, issue #3639: the SDK no longer has the camera.
                lose_link_locked(captured, removal_reason_locked(e.what()));
                throw_closed("Switch not connected");
            }
        }
        status_cache_.invalidate();
    }

    void set_async_value(int id, double /*value*/) override {
        validate_switch_id(id);
        ensure_connected();
        throw AlpacaException("Async switch control not supported", AlpacaError::NotImplemented);
    }

    bool get_state_change_complete(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        return true;
    }

    std::string get_switch_name(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        return element_copy(id).name;
    }

    void set_switch_name(int id, const std::string& name) override {
        validate_switch_id(id);
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        (void)element_locked(id);
        elements_[static_cast<std::size_t>(id)].name = name;
    }

    std::string get_switch_description(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        return element_locked(id).description + " (" + camera_name_ + ")";
    }

    double get_min_switch_value(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        return static_cast<double>(element_copy(id).min_value);
    }

    double get_max_switch_value(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        return static_cast<double>(element_copy(id).max_value);
    }

    double get_switch_step(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        return 1.0;
    }

private:
    void ensure_connected() const {
        if (!link_.is_open()) {
            throw_closed("Switch not connected");
        }
    }

    // NotConnected with the kept loss reason (decision 0009 rule 5), else @p fallback.
    [[noreturn]] void throw_closed(std::string_view fallback) const { link_.throw_not_connected(fallback); }

    // One status frame from the cache. The refill takes the I/O lock inside the cache's own lock (order:
    // transition_mutex_, cache mutex, I/O lock, mutex_), so no caller may hold mutex_ or the I/O lock around the cache.
    //
    // Issue #3639: the SDK answers the heater and fan of a pulled camera with their last values and POA_OK until
    // something re-enumerates, and POA_ERROR_INVALID_ID (NotConnected through the wrapper) after that. So the refill
    // ends with the temperature read when the camera answered it at connect, and a reading below absolute zero or a
    // NotConnected from any read is removal evidence: the link is lost at once (decision 0009 rule 2a) and the frame
    // comes back closed, never counted toward the fault latch. Any other failure is a failed read for the latch.
    ThermalStatus fetch_status() const {
        return status_cache_.get([this] {
            std::lock_guard<std::mutex> io(io_mutex_);
            const auto captured = link_.load();
            ThermalStatus fresh;
            std::vector<ThermalElement> elements;
            int camera_id = -1;
            bool temperature_check = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                elements = elements_;
                camera_id = camera_id_;
                temperature_check = temperature_check_;
            }
            if (camera_id < 0) {
                // A disconnect won the race, or the link was lost; its reset() drops this frame, and it is no
                // link fault.
                fresh.closed = true;
                return fresh;
            }
            try {
                for (std::size_t i = 0; i < elements.size(); ++i) {
                    fresh.values[i] = elements[i].kind == ThermalElementKind::DewHeater
                                          ? sdk_.get_heater_power_percent(camera_id)
                                          : sdk_.get_fan_power_percent(camera_id);
                }
                if (temperature_check) {
                    if (const double celsius = sdk_.get_temperature_c(camera_id); celsius < kAbsoluteZeroC) {
                        lose_link_locked(captured, removal_reason_locked("the SDK reported a CCD temperature of " +
                                                                         std::to_string(celsius) + " C"));
                        return ThermalStatus{.values = {}, .closed = true};
                    }
                }
            } catch (const AlpacaException& e) {
                if (!util::is_link_loss(e)) {
                    throw;  // a fault: the cache counts it toward the latch
                }
                lose_link_locked(captured, removal_reason_locked(e.what()));
                return ThermalStatus{.values = {}, .closed = true};
            }
            return fresh;
        });
    }

    // Caller holds io_mutex_. The loss reason for removal evidence: the camera by serial, what showed it, and what to
    // do (decision 0009 rule 5).
    std::string removal_reason_locked(const std::string& evidence) const {
        std::string serial;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            serial = serial_number_;
        }
        return "Player One camera " + serial + " was removed (" + evidence + "); Connect again when it is back";
    }

    // Decision 0009 rule 3: Connected false, members NotConnected, DeviceState empty, the camera closed here (best
    // effort: a camera the camera driver holds stays open through the wrapper's reference count), the reason kept for
    // get_link_fault() until the next Connect or Disconnect, the stamp taken once on the task clock, one WARN. Caller
    // holds io_mutex_ (no device call in flight) and no other driver lock. @p captured is the link word loaded before
    // the device call, so a Connect or Disconnect since then makes mark_lost() refuse. Returns whether it lost the
    // link.
    bool lose_link_locked(util::LostLinkLatch::Word captured, const std::string& reason) const {
        if (!link_.mark_lost(captured, reason, clock_.now())) {
            return false;
        }
        ALPACA_LOG_WARN("PlayerOne", "Player One thermal switch lost: " + reason);
        int close_id = -1;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            close_id = std::exchange(camera_id_, -1);
            elements_.clear();
        }
        if (close_id >= 0) {
            try {
                sdk_.close_camera(close_id);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("PlayerOne", std::string("Thermal switch close at a lost link failed: ") + e.what());
            }
        }
        return true;
    }

    // Decision 0009 rule 2(b), issue #3253 (the ZWO EFW shape): a status fault that has stood for
    // util::kLinkStalenessBound on the task clock, with no good read since it latched, is a lost link (rule 3):
    // Connected false, members NotConnected, DeviceState empty, the camera closed here, the reason kept for
    // get_link_fault() until the next Connect or Disconnect, one WARN. Caller holds io_mutex_ (no device call is in
    // flight) and no other driver lock. @p captured is the link word the read loaded before its refill, so a Connect
    // or Disconnect since then makes mark_lost() refuse and the new session is never dropped on the old one's fault.
    void lose_link_if_fault_stale_locked(util::LostLinkLatch::Word captured) const {
        if (!status_cache_.fault_stale()) {
            return;
        }
        const std::string seconds = std::to_string(util::kLinkStalenessBound.count());
        // Decision 0009 rules 3 and 5: the reason and the task-clock stamp are latched with the loss, in one step. The
        // camera may still be attached (a failed read, not a removal), so the helper closes it: best effort, the loss
        // stands whatever the close does.
        (void)lose_link_locked(captured, "Player One thermal switch did not answer for " + seconds + " s (" +
                                             status_cache_.fault() + "); Connect again when it answers");
    }

    // ID validation runs before the connection check (ASCOM: out-of-range ID
    // is InvalidValue even while disconnected). Disconnected, the bound is
    // the potential element count; connected, the probed per-model count.
    void validate_switch_id_locked(int id) const {
        const int limit = link_.is_open() ? static_cast<int>(elements_.size()) : kMaxThermalElements;
        if (id < 0 || id >= limit) {
            throw AlpacaException("Switch ID out of range", AlpacaError::InvalidValue);
        }
    }

    void validate_switch_id(int id) const {
        std::lock_guard<std::mutex> lock(mutex_);
        validate_switch_id_locked(id);
    }

    // Caller holds mutex_. A disconnect between the caller's ensure_connected() and this lock has cleared the list
    // while the disconnected bound still admits the id: NotConnected, never an index past the end.
    const ThermalElement& element_locked(int id) const {
        validate_switch_id_locked(id);
        if (static_cast<std::size_t>(id) >= elements_.size()) {
            throw AlpacaException("Switch not connected", AlpacaError::NotConnected);
        }
        return elements_[static_cast<std::size_t>(id)];
    }

    ThermalElement element_copy(int id) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return element_locked(id);
    }

    int camera_id_copy() const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (camera_id_ < 0) {
            throw_closed("Camera ID not available");
        }
        return camera_id_;
    }

    // Pure: the caller publishes the result under mutex_. Throws when the camera has neither control.
    static std::vector<ThermalElement> build_elements(const PlayerOneConfigCaps& caps,
                                                      const util::ThermalCameraCandidate& bound,
                                                      const std::vector<util::ThermalCameraCandidate>& listed) {
        std::vector<ThermalElement> elements;
        if (caps.has_heater_power) {
            ThermalElement e;
            e.kind = ThermalElementKind::DewHeater;
            e.name = "DewHeater";
            e.description = "Player One camera anti-dew lens heater power, percent";
            e.writable = caps.heater_power_writable;
            e.min_value = caps.heater_power_min;
            e.max_value = caps.heater_power_max;
            elements.push_back(std::move(e));
        }
        if (caps.has_fan_power) {
            ThermalElement e;
            e.kind = ThermalElementKind::Fan;
            e.name = "Fan";
            e.description = "Player One camera radiator fan power, percent";
            e.writable = caps.fan_power_writable;
            e.min_value = caps.fan_power_min;
            e.max_value = caps.fan_power_max;
            elements.push_back(std::move(e));
        }
        if (elements.empty()) {
            const std::string message = util::thermal_capability_refusal(bound, listed, kThermalLabels);
            ALPACA_LOG_WARN("PlayerOne", message);
            throw AlpacaException(message, AlpacaError::NotImplemented);
        }
        return elements;
    }

    std::unique_ptr<ThermalSdkOverCameraSdk> owned_sdk_;
    // Injected SDK seam: must outlive the driver (owned_sdk_ when the factory built it).
    PlayerOneThermalSdk& sdk_;
    util::TaskClock& clock_;
    int device_number_;
    int camera_index_;
    std::string bound_serial_;
    // Under mutex_; mutable: a staleness loss found by the const getter closes the camera.
    mutable int camera_id_{-1};
    std::string serial_number_;
    std::string camera_name_;
    mutable std::vector<ThermalElement> elements_;
    bool temperature_check_{false};  // under mutex_: the camera answered the temperature read at connect (#3639)
    // Connected, the loss reason (decision 0009 rule 5) and the loss stamp (rule 3): begin_connect(),
    // begin_disconnect() and publish_open() in set_connected(), mark_lost() on a fault past the staleness bound.
    mutable util::LostLinkLatch link_;
    // Lock order: transition_mutex_, then the status cache's mutex, then io_mutex_, then mutex_ (a leaf:
    // it guards identity and the element list, never held across an SDK call). transition_mutex_ spans
    // set_connected() only and no getter takes it; io_mutex_ serialises every camera call.
    std::mutex transition_mutex_;
    mutable std::mutex io_mutex_;
    mutable std::mutex mutex_;
    mutable util::TtlStatusCache<ThermalStatus> status_cache_;
    std::function<void()> read_gap_hook_;  // set by a test before any concurrent call; null in production
};

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(SwitchDriver& driver) {
    return dynamic_cast<PlayerOneSwitchDriver&>(driver).consume_link_lost_at_for_testing();
}

void set_read_gap_hook_for_testing(SwitchDriver& driver, std::function<void()> hook) {
    dynamic_cast<PlayerOneSwitchDriver&>(driver).set_read_gap_hook_for_testing(std::move(hook));
}

std::unique_ptr<SwitchDriver> create_playerone_switch(int device_number, int camera_index,
                                                      const std::string& camera_serial) {
    return std::make_unique<PlayerOneSwitchDriver>(device_number, camera_index, camera_serial,
                                                   ThermalSdkOverCameraSdk::production(), util::default_task_clock());
}

std::unique_ptr<SwitchDriver> create_playerone_switch(int device_number, int camera_index,
                                                      const std::string& camera_serial, PlayerOneSDK& sdk,
                                                      util::TaskClock& clock) {
    auto adapter = std::make_unique<ThermalSdkOverCameraSdk>(sdk);
    auto& thermal = *adapter;
    return std::make_unique<PlayerOneSwitchDriver>(device_number, camera_index, camera_serial, thermal, clock,
                                                   std::move(adapter));
}

std::unique_ptr<SwitchDriver> create_playerone_switch(int device_number, int camera_index, PlayerOneThermalSdk& sdk,
                                                      util::TaskClock& clock) {
    return std::make_unique<PlayerOneSwitchDriver>(device_number, camera_index, std::string(), sdk, clock);
}

std::vector<util::ThermalCameraCandidate> list_playerone_thermal_cameras(PlayerOneSDK& sdk) {
    ThermalSdkOverCameraSdk thermal(sdk);
    return thermal_candidates(thermal, thermal.enumerate_cameras());
}

std::vector<util::ThermalCameraCandidate> list_playerone_thermal_cameras() {
    return list_playerone_thermal_cameras(PlayerOneSDKWrapper::instance());
}

}  // namespace alpacacore::vendor::playerone
