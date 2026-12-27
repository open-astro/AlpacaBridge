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
#include <alpacacore/vendor/touptek/touptek_sdk_wrapper.h>
#include <alpacacore/vendor/touptek/touptek_thermal_switch_driver.h>
#include <alpacacore/version.h>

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

#include "camera_by_serial.h"
#include "camera_identity_text.h"
#include "device_check.h"

namespace alpacacore::vendor::touptek {

namespace {

constexpr const char* kLogTag = "ToupTek";

// A camera exposes at most a dew heater, a fan, and the tail LED. Used as the
// switch-ID bound while disconnected, before the per-model element list is probed.
constexpr int kMaxThermalElements = 3;

enum class ThermalElementKind : std::uint8_t { DewHeater, Fan, TailLight };

// Every element (heater, fan, tail light) is writable.
struct ThermalElement {
    ThermalElementKind kind{};
    std::string name;
    std::string description;
    long min_value{};
    long max_value{};
};

constexpr util::ThermalSwitchLabels kThermalLabels{"ToupTek", "dew heater or fan"};

// From the enumeration flags alone, no open: the index is the position in
// enumerate_cameras(), which is what cameraIndex has always meant. The tail
// light has no flag, so a camera with only that is listed without controls
// (Auto skips it; a pinned index still binds it and the probe decides).
// `candidates` is a parameter, not a local, so the caller owns its cleanup if a copy throws: the function has no
// line that only an exception reaches (#2892).
std::vector<util::ThermalCameraCandidate> thermal_candidates(
    const std::vector<ToupCameraInfo>& cameras, std::vector<util::ThermalCameraCandidate> candidates = {}) {
    candidates.reserve(cameras.size());
    for (std::size_t i = 0; i < cameras.size(); ++i) {
        util::ThermalCameraCandidate candidate;
        candidate.index = static_cast<int>(i);
        candidate.name = cameras[i].name;
        candidate.has_thermal = cameras[i].supports_heat || (cameras[i].supports_fan && cameras[i].max_fan_speed > 0);
        candidates.push_back(std::move(candidate));
    }
    return candidates;
}

}  // namespace

class ToupTekThermalSwitchDriver : public SwitchDriver, protected alpacacore::AsyncConnectable {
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

    ToupTekThermalSwitchDriver(int device_number, ToupThermalBinding binding, ToupTekSDK& sdk, util::TaskClock& clock)
        : AsyncConnectable(kLogTag),
          sdk_(sdk),
          clock_(clock),
          device_number_(device_number),
          binding_(std::move(binding)),
          camera_name_("ToupTek Camera"),
          // The TTL and the fault stamp read the injected clock (decision 0005), so a test ages both with advance().
          status_cache_("ToupTek thermal switch", kStatusTtl, 3, kLogTag, clock) {}

    ~ToupTekThermalSwitchDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        if (link_.is_open()) {
            try {
                ToupTekThermalSwitchDriver::set_connected(false);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN(kLogTag, "Error during thermal switch destruction: " + std::string(e.what()));
            }
        }
    }

    int get_device_number() const override { return device_number_; }

    // Camera model + function (decision 0024), so two cameras' switches are told apart; "ToupTek Thermal Switch"
    // until a connect names the camera.
    std::string get_name() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (camera_name_ == "ToupTek Camera") return "ToupTek Thermal Switch";
        return util::branded_name("ToupTek", camera_name_) + " Thermal Switch";
    }

    DeviceType get_device_type() const override { return DeviceType::Switch; }

    std::string fallback_unique_id() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!serial_number_.empty()) {
            return "TOUPTEK_THERMALSW_SN_" + serial_number_;
        }
        return "TOUPTEK_THERMALSW_" + std::to_string(device_number_);
    }

    std::string get_description() const override { return "ToupTek camera dew heater and fan switch"; }

    std::string get_driver_info() const override { return "AlpacaCore ToupTek Thermal Switch"; }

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
            std::string connected_serial;
            {
                std::lock_guard<std::mutex> io(io_mutex_);
                const auto cameras = sdk.enumerate_cameras();
                const auto candidates = thermal_candidates(cameras);
                // Shared, reference-counted open — coexists with the camera device.
                const OpenedToupCamera opened = open_bound_camera(cameras, candidates);
                HToupcam handle = opened.handle;
                const auto& info = cameras[opened.slot];
                bound_ = candidates[opened.slot];
                listed_ = candidates;
                try {
                    std::string serial_number = binding_.serial.empty() ? sdk.get_serial_number(handle) : opened.serial;
                    connected_serial = serial_number;
                    std::vector<ThermalElement> elements = build_elements(sdk, handle, info);
                    device_check_ = device_check_usable(sdk, handle, "ToupTek thermal switch", kLogTag);
                    handle_ = handle;
                    // The short state lock publishes identity and the element list at the end of connect.
                    std::lock_guard<std::mutex> lock(mutex_);
                    camera_id_ = info.id;
                    camera_name_ = info.name;
                    serial_number_ = std::move(serial_number);
                    probed_element_count_ = static_cast<int>(elements.size());
                    elements_ = std::move(elements);
                } catch (...) {
                    handle_ = nullptr;
                    sdk.close_camera(handle);
                    throw;
                }
            }
            // After the I/O lock is released: the cache lock is taken before it, never inside it.
            status_cache_.reset();
            link_.publish_open();
            remember_camera(connected_serial);
            return;
        }

        // Clear driver state before the SDK close: if the close throws the error still surfaces,
        // but the driver must not stay half-connected.
        link_.begin_disconnect();  // the loss stamp stays for the next Connect (decision 0009 Alternative E)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            camera_id_.clear();
            elements_.clear();
            // Clear the serial so get_unique_id() falls back to the device-number
            // form while disconnected instead of reporting the previous camera's
            // SN-based ID (matches the camera driver's disconnect path).
            serial_number_.clear();
            camera_name_ = "ToupTek Camera";  // ctor default; full cleanup symmetry
        }
        status_cache_.reset();
        // Waits for a read in flight: the shared handle is never closed under one.
        std::lock_guard<std::mutex> io(io_mutex_);
        if (handle_) {
            const HToupcam handle = handle_;
            handle_ = nullptr;
            sdk.close_camera(handle);
        }
    }

    int get_max_switch() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (link_.is_open()) {
            return static_cast<int>(elements_.size());
        }
        // Once we have probed this camera, keep reporting that count so MaxSwitch
        // doesn't jump between connect states. Before the first connect the real
        // count is unknown, so report the worst-case upper bound.
        return probed_element_count_ > 0 ? probed_element_count_ : kMaxThermalElements;
    }

    bool get_can_write(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        (void)element_copy(id);  // NotConnected / InvalidValue
        return true;
    }

    bool get_can_async(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        return false;
    }

    bool get_switch(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        const ThermalElement element = element_copy(id);
        return static_cast<double>(read_value(id)) > static_cast<double>(element.min_value);
    }

    void set_switch(int id, bool state) override {
        validate_switch_id(id);
        ensure_connected();
        // Resolve the target level (max for on / min for off) from one element copy and write it
        // against that copy, so the level always belongs to the element it is written to.
        const ThermalElement element = element_copy(id);
        // The element's own min_value/max_value are trivially in range, so no
        // separate bounds check is needed (unlike the free-value set path).
        write_element_value(id, element, state ? element.max_value : element.min_value);
    }

    void set_async(int id, bool /*state*/) override {
        validate_switch_id(id);
        ensure_connected();
        throw AlpacaException("Async switch control not supported", AlpacaError::NotImplemented);
    }

    double get_switch_value(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        (void)element_copy(id);  // NotConnected / InvalidValue, as before the cache
        return static_cast<double>(read_value(id));
    }

    static constexpr const char* kFanOffWhileCooling =
        "Turn the cooler off (CoolerOn = false) before turning the fan off: the camera stops its cooler when the fan "
        "stops and does not restart it";

    // Under io_mutex_. True when the camera reports its cooler (TEC) on. A camera that cannot answer has no cooler
    // to stop, so the fan write goes ahead.
    bool cooler_running_locked() {
        try {
            return sdk_.get_tec_enable(handle_);
        } catch (const std::exception& e) {
            ALPACA_LOG_DEBUG("ToupTek", "Thermal switch: cooler state unreadable (" + std::string(e.what()) + ")");
            return false;
        }
    }

    // Writes value_long to the element's SDK control under the I/O lock, which a disconnect takes before
    // it closes the shared handle (no use-after-close). `element` is the copy value_long was resolved
    // against; if a reconnect to another model replaced the element since, the write is refused rather
    // than sent to a different control.
    void write_element_value(int id, const ThermalElement& element, long value_long) {
        if (write_gap_hook_) write_gap_hook_();  // test seam: set_write_gap_hook_for_testing(), no lock held
        {
            std::lock_guard<std::mutex> io(io_mutex_);
            if (!link_.is_open() || !handle_) {
                throw_closed("Camera handle not available");
            }
            {
                std::lock_guard<std::mutex> lock(mutex_);
                const auto index = static_cast<std::size_t>(id);
                if (index >= elements_.size() || elements_[index].kind != element.kind ||
                    elements_[index].max_value != element.max_value) {
                    throw_closed("Camera handle not available");
                }
            }
            auto& sdk = sdk_;
            switch (element.kind) {
                case ThermalElementKind::DewHeater:
                    sdk.put_heat(handle_, static_cast<int>(value_long));
                    break;
                case ThermalElementKind::Fan:
                    if (value_long == 0 && cooler_running_locked()) {
                        // The firmware stops the cooler with the fan and does not restart it when the fan
                        // comes back (ATR2600M, issue #1993); a TEC with no fan also overheats.
                        throw AlpacaException(kFanOffWhileCooling, AlpacaError::InvalidOperation);
                    }
                    sdk.put_fan(handle_, static_cast<int>(value_long));
                    break;
                case ThermalElementKind::TailLight:
                    sdk.put_taillight(handle_, value_long != 0);
                    break;
            }
        }
        status_cache_.invalidate();
    }

    void set_switch_value(int id, double value) override {
        validate_switch_id(id);
        ensure_connected();
        const ThermalElement element = element_copy(id);
        // std::lround on NaN/Inf is undefined behaviour; reject non-finite
        // values from the HTTP API as InvalidValue first.
        if (!std::isfinite(value)) {
            throw AlpacaException(element.name + " value must be a finite number", AlpacaError::InvalidValue);
        }
        long value_long = std::lround(value);
        if (value_long < element.min_value || value_long > element.max_value) {
            throw AlpacaException(element.name + " value out of range", AlpacaError::InvalidValue);
        }
        write_element_value(id, element, value_long);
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
        ensure_connected_locked();
        validate_switch_id_locked(id);
        elements_[static_cast<std::size_t>(id)].name = name;
    }

    std::string get_switch_description(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        validate_switch_id_locked(id);
        return elements_[static_cast<std::size_t>(id)].description + " (" + camera_name_ + ")";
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

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_.consume_lost_at();
    }

    void set_write_gap_hook_for_testing(std::function<void()> hook) { write_gap_hook_ = std::move(hook); }
    void set_read_gap_hook_for_testing(std::function<void()> hook) { read_gap_hook_ = std::move(hook); }

private:
    // One refill reads every element's live value; every getter reads one of them. 100 ms as the other
    // cached request/response drivers: a write drops the frame, so the TTL only bounds how stale a change
    // made elsewhere can look.
    struct Status {
        std::vector<long> values;  // one per element, in element order
        bool closed{};             // a disconnect won the I/O lock first: not a device frame, never a link fault
    };

    static constexpr std::chrono::milliseconds kStatusTtl{100};

    // The live value of element `id`, from the cached frame. The refill runs under the cache's own mutex,
    // then the I/O lock (lock order: transition_mutex_, cache mutex, I/O lock, mutex_), so it takes no
    // driver lock and no caller may hold mutex_ or the I/O lock around the cache.
    long read_value(int id) const {
        // The session this read belongs to: a staleness loss below drops only this one, never a link a Connect
        // opened since.
        const auto captured = link_.load();
        Status status;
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
                throw_closed("Camera handle not available");  // lost, here or by another caller: NotConnected
            }
            throw;
        }
        // closed: a disconnect won the I/O lock. A frame without element `id`: a reconnect to another model
        // replaced the elements since the caller's element_copy(), which the write path refuses the same way.
        if (status.closed || static_cast<std::size_t>(id) >= status.values.size()) {
            throw_closed("Camera handle not available");
        }
        return status.values[static_cast<std::size_t>(id)];
    }

    // One status frame from the cache. The refill takes the I/O lock inside the cache's own lock.
    Status fetch_status() const {
        return status_cache_.get([this] {
            std::lock_guard<std::mutex> io(io_mutex_);
            Status fresh;
            std::vector<ThermalElement> elements;
            {
                // One hold: a disconnect clears elements_ under mutex_ without the I/O lock, so an
                // empty copy means it won the race and this is not a device frame.
                std::lock_guard<std::mutex> lock(mutex_);
                if (link_.is_open() && handle_) {
                    elements = elements_;
                }
            }
            if (elements.empty()) {
                // A disconnect that won the race has cleared the state. Returning (not throwing) keeps it
                // out of the link-health count; the disconnect's reset() drops this frame.
                fresh.closed = true;
                return fresh;
            }
            fresh.values.reserve(elements.size());
            for (const auto& element : elements) {
                fresh.values.push_back(read_element_value(element));
            }
            // Issue #3635: the SDK can answer a pulled device's reads from the open handle with success (the AAF's
            // read 0), so this device read is what fails while the cable is out. Last, so a frame read before a
            // pull is not served either; its throw is a failed read for the latch.
            if (device_check_) {
                sdk_.check_device_answers(handle_);
            }
            return fresh;
        });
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
        const std::string fault = status_cache_.fault();
        const std::string seconds = std::to_string(util::kLinkStalenessBound.count());
        // Decision 0009 rules 3 and 5: the reason and the task-clock stamp are latched with the loss, in one step.
        if (!link_.mark_lost(captured,
                             "ToupTek thermal switch did not answer for " + seconds + " s (" + fault +
                                 "); Connect again when it answers",
                             clock_.now())) {
            return;
        }
        ALPACA_LOG_WARN(kLogTag, "ToupTek thermal switch lost: status fault stood for " + seconds + " s");
        {
            std::lock_guard<std::mutex> lock(mutex_);
            elements_.clear();
        }
        // The camera may still be attached (a failed read, not a removal), so release this switch's open now:
        // best effort, the loss stands whatever the close does. The open is shared and reference counted, so a
        // camera driver's own open is untouched.
        const HToupcam handle = std::exchange(handle_, nullptr);
        if (handle) {
            try {
                sdk_.close_camera(handle);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN(kLogTag, std::string("Thermal switch close at a lost link failed: ") + e.what());
            }
        }
    }

    // Reads the live SDK value for an element. Caller holds io_mutex_ and has verified handle_ is
    // non-null (so the read is serialised against a concurrent disconnect/close).
    int read_element_value(const ThermalElement& element) const {
        auto& sdk = sdk_;
        if (element.kind == ThermalElementKind::DewHeater) return sdk.get_heat(handle_);
        if (element.kind == ThermalElementKind::Fan) return sdk.get_fan(handle_);
        return sdk.get_taillight(handle_);
    }

    void ensure_connected() const {
        if (!link_.is_open()) {
            throw_closed("Switch not connected");
        }
    }

    // NotConnected with the kept loss reason (decision 0009 rule 5), else @p fallback.
    [[noreturn]] void throw_closed(std::string_view fallback) const { link_.throw_not_connected(fallback); }

    // Caller holds mutex_. Re-checks the connection under the lock so a
    // disconnect that completed between the pre-lock ensure_connected() and
    // acquiring mutex_ cannot lead to indexing an already-cleared elements_
    // (disconnect closes the link word and clears elements_ under mutex_).
    void ensure_connected_locked() const {
        if (!link_.is_open() || elements_.empty()) {
            throw_closed("Switch not connected");
        }
    }

    // ID validation runs before the connection check (ASCOM: out-of-range ID
    // is InvalidValue even while disconnected). Disconnected, the bound is the
    // potential element count; connected, the probed per-model count.
    void validate_switch_id_locked(int id) const {
        // Disconnected, use the cached probed count when known so the ID bound
        // matches what get_max_switch() reports (else the worst-case bound).
        const int limit = link_.is_open() ? static_cast<int>(elements_.size())
                                          : (probed_element_count_ > 0 ? probed_element_count_ : kMaxThermalElements);
        if (id < 0 || id >= limit) {
            throw AlpacaException("Switch ID out of range", AlpacaError::InvalidValue);
        }
    }

    void validate_switch_id(int id) const {
        std::lock_guard<std::mutex> lock(mutex_);
        validate_switch_id_locked(id);
    }

    ThermalElement element_copy(int id) const {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        validate_switch_id_locked(id);
        return elements_[static_cast<std::size_t>(id)];
    }

    // Caller holds io_mutex_ (the probes are device calls). Returns the list; the caller publishes it.
    std::vector<ThermalElement> build_elements(ToupTekSDK& sdk, HToupcam handle, const ToupCameraInfo& info) {
        std::vector<ThermalElement> elements;
        if (info.supports_heat) {
            int heat_max = sdk.get_heat_max(handle);
            if (heat_max > 0) {
                ThermalElement e;
                e.kind = ThermalElementKind::DewHeater;
                e.name = "DewHeater";
                e.description = "ToupTek camera anti-fog dew heater level";
                e.min_value = 0;
                e.max_value = heat_max;
                elements.push_back(std::move(e));
            }
        }
        if (info.supports_fan && info.max_fan_speed > 0) {
            ThermalElement e;
            e.kind = ThermalElementKind::Fan;
            e.name = "Fan";
            e.description = "ToupTek camera radiator fan speed; it cannot be turned off while the cooler is on";
            e.min_value = 0;
            e.max_value = static_cast<long>(info.max_fan_speed);
            elements.push_back(std::move(e));
        }
        // The tail indicator LED has no capability flag — probe by reading the
        // option, and expose it as a boolean switch only if the camera accepts
        // it. Astro users typically turn it off to avoid reflections/light leaks.
        try {
            (void)sdk.get_taillight(handle);
            ThermalElement e;
            e.kind = ThermalElementKind::TailLight;
            e.name = "TailLight";
            e.description = "ToupTek camera tail indicator LED (turn off to avoid light leaks)";
            e.min_value = 0;
            e.max_value = 1;
            elements.push_back(std::move(e));
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): no tail light, skipped
            // Camera doesn't support the tail-light option; skip it.
        }
        if (elements.empty()) {
            const std::string message = util::thermal_capability_refusal(bound_, listed_, kThermalLabels);
            ALPACA_LOG_WARN(kLogTag, message);
            throw AlpacaException(message, AlpacaError::NotImplemented);
        }
        return elements;
    }

    // Opens the camera this switch means: by serial once one is known, else by index or Auto. The serial is filled
    // in only on the first path. Under io_mutex_, mutex_ free; the caller owns the returned open.
    OpenedToupCamera open_bound_camera(const std::vector<ToupCameraInfo>& cameras,
                                       const std::vector<util::ThermalCameraCandidate>& candidates) {
        if (!binding_.serial.empty()) {
            return open_toup_camera_by_serial(sdk_, cameras, {binding_.serial, "", binding_.camera_index}, kLogTag);
        }
        util::ThermalCameraRequest request;
        request.camera_index = binding_.camera_index;
        const auto choice = util::choose_thermal_camera(request, candidates, kThermalLabels);
        if (!choice.chosen.has_value()) {
            ALPACA_LOG_WARN(kLogTag, choice.refusal);
            throw AlpacaException(choice.refusal, choice.error_code);
        }
        return {*choice.chosen, sdk_.open_camera_by_id(cameras[*choice.chosen].id), ""};
    }

    // After a successful connect by a pinned index: later connects open this camera and no other (issue #4124), and
    // the config entry stores its serial. Auto means "the one heater camera", whichever it is, so it learns nothing.
    // Under transition_mutex_ only. A failed save never fails the connect; the next connect tries it again.
    void remember_camera(const std::string& serial) {
        if (binding_.camera_index < 0 || !toup_serial_names_a_camera(serial)) return;
        if (binding_.serial != serial) serial_unsaved_ = true;
        binding_.serial = serial;
        if (!serial_unsaved_ || !binding_.on_serial_learned) return;
        try {
            binding_.on_serial_learned(serial);
            serial_unsaved_ = false;
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN(kLogTag, "Could not store the thermal switch's camera serial: " + std::string(e.what()));
        }
    }

    // Injected SDK seam (issue #104); see touptek_sdk_wrapper.h.
    ToupTekSDK& sdk_;
    util::TaskClock& clock_;
    int device_number_;
    // Which camera to open; the connect fills in the serial it learned. Touched by set_connected() only.
    ToupThermalBinding binding_;
    bool serial_unsaved_{false};
    std::string camera_id_;
    std::string serial_number_;
    std::string camera_name_;
    // The connect's camera listing, for the refusal when the bound camera has no controls.
    util::ThermalCameraCandidate bound_;
    std::vector<util::ThermalCameraCandidate> listed_;
    // handle_ and device_check_ are guarded by io_mutex_. The identity fields above (camera_id_, serial_number_,
    // camera_name_), elements_ and probed_element_count_ are guarded by mutex_ (written at the end of connect and by
    // disconnect); bound_ and listed_ are touched by set_connected() only.
    mutable HToupcam handle_{nullptr};  // mutable: a staleness loss found by a const getter closes it
    bool device_check_{false};          // issue #3635: set at connect, read by the refill
    mutable std::vector<ThermalElement> elements_;
    int probed_element_count_ = 0;  // guarded by mutex_; cached MaxSwitch after first probe
    // Connected, the loss reason (decision 0009 rule 5) and the loss stamp (rule 3): begin_connect(),
    // begin_disconnect() and publish_open() in set_connected(), mark_lost() on a fault past the staleness bound.
    mutable util::LostLinkLatch link_;
    // Lock order: transition_mutex_, then the status cache's mutex, then io_mutex_, then mutex_ (a leaf).
    // transition_mutex_ spans set_connected() only and no getter takes it; io_mutex_ serialises the wire.
    std::mutex transition_mutex_;
    mutable std::mutex io_mutex_;
    mutable std::mutex mutex_;
    mutable util::TtlStatusCache<Status> status_cache_;
    std::function<void()> write_gap_hook_;  // set by a test before any concurrent call; null in production
    std::function<void()> read_gap_hook_;   // set by a test before any concurrent call; null in production
};

std::unique_ptr<SwitchDriver> create_touptek_thermal_switch(int device_number, int camera_index) {
    return create_touptek_thermal_switch(device_number, camera_index, ToupTekSDKWrapper::instance());
}

std::unique_ptr<SwitchDriver> create_touptek_thermal_switch(int device_number, int camera_index, ToupTekSDK& sdk,
                                                            util::TaskClock& clock) {
    ToupThermalBinding binding;
    binding.camera_index = camera_index;
    return create_touptek_thermal_switch(device_number, std::move(binding), sdk, clock);
}

std::unique_ptr<SwitchDriver> create_touptek_thermal_switch(int device_number, ToupThermalBinding binding,
                                                            ToupTekSDK& sdk, util::TaskClock& clock) {
    return std::make_unique<ToupTekThermalSwitchDriver>(device_number, std::move(binding), sdk, clock);
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(SwitchDriver& driver) {
    return dynamic_cast<ToupTekThermalSwitchDriver&>(driver).consume_link_lost_at_for_testing();
}

void set_write_gap_hook_for_testing(SwitchDriver& driver, std::function<void()> hook) {
    dynamic_cast<ToupTekThermalSwitchDriver&>(driver).set_write_gap_hook_for_testing(std::move(hook));
}

void set_read_gap_hook_for_testing(SwitchDriver& driver, std::function<void()> hook) {
    dynamic_cast<ToupTekThermalSwitchDriver&>(driver).set_read_gap_hook_for_testing(std::move(hook));
}

std::vector<util::ThermalCameraCandidate> list_touptek_thermal_cameras(ToupTekSDK& sdk) {
    return thermal_candidates(sdk.enumerate_cameras());
}

std::vector<util::ThermalCameraCandidate> list_touptek_thermal_cameras() {
    return list_touptek_thermal_cameras(ToupTekSDKWrapper::instance());
}

}  // namespace alpacacore::vendor::touptek
