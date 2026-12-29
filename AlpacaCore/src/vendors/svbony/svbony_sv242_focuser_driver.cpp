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
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/polled_state.h>
#include <alpacacore/vendor/svbony/svbony_sv242_focuser_driver.h>
#include <alpacacore/vendor/svbony/svbony_sv242_protocol_wrapper.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace alpacacore::vendor::svbony {

namespace {
constexpr const char* kLogTag = "SVBONY SV242";
constexpr auto kPollPeriod = std::chrono::milliseconds(250);
constexpr int kFaultThreshold = 3;
constexpr auto kTemperaturePeriod = std::chrono::seconds(2);
// A move that is not at its target reads as moving until the motor has been still this long: a late start, a pause
// before the final approach, or a fault state left from an earlier move does not end it. TODO(svbony): measure how
// soon the state follows a move command, and whether a finished move always ends on its target.
constexpr auto kStillBound = std::chrono::seconds(1);
}  // namespace

// Same shape as the QHY Q-Focuser: every getter serves the poll's last frame (decisions 0010 and 0016), PolledState
// owns the fault latch and the staleness bound (decision 0009). It writes no stored setting: max travel, reverse and
// backlash stay as the owner set them in SVBONY's software.
class SvbonySv242FocuserDriver : public FocuserDriver, protected alpacacore::AsyncConnectable {
public:
    ALPACA_EXPOSE_CONNECT_ERROR()

    SvbonySv242FocuserDriver(int device_number, std::string port_path, util::ConnectionResolver<std::string> resolver,
                             util::TaskClock& clock)
        : AsyncConnectable("SVBONY"),
          clock_(clock),
          device_number_(device_number),
          port_path_(std::move(port_path)),
          resolver_(std::move(resolver)),
          state_(
              clock_, poll_generation_, {kPollPeriod, kFaultThreshold, 2 * kPollPeriod, kLogTag},
              [this] { return probe(); },
              [this] {
                  link_lost_at_.note(clock_.now());
                  protocol_.disconnect();
              }) {}

    ~SvbonySv242FocuserDriver() override {
        shutdown_connection();
        teardown();
    }

    int get_device_number() const override { return device_number_; }
    std::string get_name() const override { return "SVBONY SV242"; }
    DeviceType get_device_type() const override { return DeviceType::Focuser; }
    std::string fallback_unique_id() const override { return "SVBONY_SV242_" + std::to_string(device_number_); }
    std::string get_description() const override { return "SVBONY SV242 electronic focuser"; }
    std::string get_driver_info() const override { return "AlpacaCore SVBONY SV242 Focuser Driver"; }
    std::string get_driver_version() const override { return alpacacore::kVersion; }
    int get_interface_version() const override { return 4; }

    std::optional<std::string> get_device_firmware() const override {
        std::lock_guard<std::mutex> lock(firmware_mutex_);
        if (firmware_.empty()) return std::nullopt;
        return firmware_;
    }

    bool get_connected() const override { return connected_.load() && link_up(); }
    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        std::lock_guard<std::mutex> transition(transition_mutex_);
        const bool live = connected_.load() && link_up();
        // The raw flag for a disconnect: a lost link still has to be torn down.
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) return;
        if (connected && consume_pending_disconnect(live)) return;
        if (connected ? live : !connected_.load()) return;

        teardown();  // the disconnect, or a lost link's leftovers before a relink
        if (!connected) {
            ALPACA_LOG_INFO(kLogTag, "Disconnected");
            return;
        }
        (void)link_lost_at_.consume();
        std::string firmware;
        util::connect_resolved(
            port_path_, resolved_, resolver_,
            [this, &firmware](const std::string& port) {
                try {
                    firmware = protocol_.connect(port);
                } catch (const AlpacaException& e) {
                    if (util::serial_endpoint_stale(port)) throw util::StaleEndpoint(e.what(), e.error_code());
                    throw;
                }
            },
            kLogTag);
        // The first frame before Connected reads true, so every getter has an answer when Connect returns.
        if (!state_.start()) {
            teardown();
            throw AlpacaException("The SV242 answered but did not report its state", AlpacaError::DriverException);
        }
        {
            std::lock_guard<std::mutex> lock(firmware_mutex_);
            firmware_ = firmware;
        }
        connected_.store(true);
        ALPACA_LOG_INFO(kLogTag, "Connected on " + port_path_ + " (firmware " + firmware + ")");
    }

    bool get_absolute() const override { return true; }

    bool get_is_moving() const override {
        const StateFrame frame = served_frame();
        // A failed move keeps its error until the next Move or a reconnect.
        if (!frame.move_failure.empty()) throw AlpacaException(frame.move_failure, AlpacaError::DriverException);
        return frame.moving;
    }

    int get_max_step() const override { return served_frame().max_step; }
    int get_max_increment() const override { return served_frame().max_step; }
    int get_position() const override { return served_frame().position; }

    double get_step_size() const override {
        ensure_connected();
        throw AlpacaException("Step size not available for this focuser", AlpacaError::PropertyNotImplemented);
    }

    bool get_temp_comp_available() const override {
        ensure_connected();
        return false;
    }
    bool get_temp_comp() const override {
        ensure_connected();
        return false;
    }
    void set_temp_comp(bool) override {
        ensure_connected();
        throw AlpacaException("Temperature compensation not supported", AlpacaError::NotImplemented);
    }

    double get_temperature() const override {
        const StateFrame frame = served_frame();
        if (!frame.temperature_at || clock_.now() - *frame.temperature_at >= util::kLinkStalenessBound) {
            throw AlpacaException("The SV242 has not answered a temperature request", AlpacaError::DriverException);
        }
        if (!frame.temperature) {
            throw AlpacaException("The SV242 has no temperature reading", AlpacaError::PropertyNotImplemented);
        }
        return *frame.temperature;
    }

    // Never refused for a link fault: a stop is always sent (decision 0009 rule 1).
    void halt() override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(command_mutex_);
        try {
            protocol_.stop();
        } catch (const UnconfirmedCommand&) {
            // The motor may have stopped as asked, which is no failed move. The poll finds out whether it runs.
            state_.write([](StateFrame& frame) { frame.target.reset(); });
            throw;
        }
        // Asked rather than assumed; when it does not say, the next poll does.
        std::optional<bool> moving;
        try {
            moving = protocol_.is_moving();
        } catch (const AlpacaException& e) {
            ALPACA_LOG_DEBUG(kLogTag, std::string("No motion reply after a Halt: ") + e.what());
        }
        state_.write([moving](StateFrame& frame) {
            frame.target.reset();
            if (moving) frame.moving = *moving;
        });
    }

    void move(int position) override {
        ensure_connected();
        const int max_step = served_frame().max_step;  // refused while the link is faulted
        if (max_step < 1) {
            // Clamping to it would send the drawtube to 0.
            throw AlpacaException("The SV242 reports no maximum travel; set it in SVBONY's software first",
                                  AlpacaError::InvalidOperation);
        }
        // Outside 0..MaxStep goes to that limit (#2028).
        position = std::clamp(position, 0, max_step);
        // Held across the exchange, so the frame records moves and halts in the order the focuser got them.
        std::lock_guard<std::mutex> lock(command_mutex_);
        const auto note_move = [this, position] {
            state_.write([position](StateFrame& frame) {
                frame.target = position;
                frame.still_since.reset();
                frame.moving = true;
                frame.move_failure.clear();
            });
        };
        try {
            protocol_.move_to(position);
        } catch (const UnconfirmedCommand&) {
            note_move();  // the motor may be running; the poll finds out
            throw;
        }
        note_move();
    }

private:
    struct StateFrame {
        int position = 0;
        int max_step = 0;
        bool moving = false;
        std::optional<int> target;                                      ///< of the Move under way
        std::optional<util::TaskClock::clock::time_point> still_since;  ///< first still poll away from the target
        std::string move_failure;
        std::optional<double> temperature;  ///< empty when the focuser says it has none
        std::optional<util::TaskClock::clock::time_point> temperature_at;
        std::optional<util::TaskClock::clock::time_point> temperature_asked_at;
    };

    std::string get_link_fault() const override {
        auto fault = state_.fault();
        if (!fault.empty()) return fault;
        return link_up() ? std::string() : "SV242 link lost";
    }

    std::optional<std::chrono::nanoseconds> device_state_age() const override { return state_.age(); }

    bool link_up() const { return protocol_.link_alive() && !state_.link_lost(); }

    void ensure_connected() const {
        if (!connected_.load()) throw AlpacaException("Focuser not connected", AlpacaError::NotConnected);
        if (!link_up()) {
            throw AlpacaException("Focuser link lost; Connect again once the focuser is back",
                                  AlpacaError::NotConnected);
        }
    }

    StateFrame served_frame() const {
        ensure_connected();
        return state_.served().value;
    }

    // On the poll thread, with no driver lock held.
    StateFrame probe() {
        try {
            return sample();
        } catch (...) {
            if (!protocol_.link_alive()) {  // the port is gone: lost now, not after the staleness bound
                link_lost_at_.note(clock_.now());
                state_.lose_link();
            }
            throw;
        }
    }

    StateFrame sample() {
        const auto previous = state_.read();
        StateFrame frame = previous ? previous->value : StateFrame{};
        // Motion first: a position read after "not moving" is the final one.
        const bool motor_on = protocol_.is_moving();
        const Sv242Config config = protocol_.read_config();
        const auto now = clock_.now();
        frame.position = config.position;
        frame.max_step = config.max_position;
        frame.moving = motor_on || config.state == kSv242StateMoving;
        if (frame.moving) {
            frame.still_since.reset();
        } else if (frame.target) {
            // From the first still poll, not the last moving one: polls lost in between are not stillness.
            if (!frame.still_since) frame.still_since = now;
            if (frame.position == *frame.target) {
                frame.target.reset();
            } else if (now - *frame.still_since < kStillBound) {
                frame.moving = true;
            } else {
                frame.move_failure = "The SV242 stopped at " + std::to_string(frame.position) + " on the way to " +
                                     std::to_string(*frame.target);
                if (config.state == kSv242StateFault) frame.move_failure += ": motor fault" + fault_detail();
                ALPACA_LOG_ERROR(kLogTag, frame.move_failure);
                frame.target.reset();
            }
        }
        if (!frame.temperature_asked_at || now - *frame.temperature_asked_at >= kTemperaturePeriod) {
            frame.temperature_asked_at = now;
            try {
                frame.temperature = protocol_.read_temperature();
                frame.temperature_at = now;
            } catch (const AlpacaException& e) {
                if (e.error_code() == AlpacaError::NotConnected) throw;
                ALPACA_LOG_DEBUG(kLogTag, std::string("Temperature not read: ") + e.what());
            }
        }
        return frame;
    }

    std::string fault_detail() {
        try {
            const std::string detail = protocol_.read_fault();
            return detail.empty() ? detail : " (" + detail + ")";
        } catch (const AlpacaException& e) {
            if (e.error_code() == AlpacaError::NotConnected) throw;
            return {};
        }
    }

    // Driver state first, then the poll, then the port. Safe on a driver that never connected.
    void teardown() {
        {
            std::lock_guard<std::mutex> lock(firmware_mutex_);
            firmware_.clear();
        }
        connected_.store(false);
        state_.stop_and_join();
        protocol_.disconnect();
        state_.reset();
    }

    util::TaskClock& clock_;
    const int device_number_;
    std::string port_path_;
    util::ConnectionResolver<std::string> resolver_;  // empty for a configured port
    bool resolved_ = false;
    std::atomic<bool> connected_{false};
    Sv242ProtocolWrapper protocol_;
    util::LinkLostStamp link_lost_at_;

    std::mutex transition_mutex_;  // whole connects and disconnects; never taken by a getter
    std::mutex command_mutex_;     // Move and Halt, across their exchanges; never taken by a getter or the poll
    mutable std::mutex firmware_mutex_;
    std::string firmware_;
    util::OperationGeneration poll_generation_;
    util::PolledState<StateFrame> state_;  // last: joins its poll while the rest is alive
};

std::unique_ptr<FocuserDriver> create_svbony_sv242_focuser(int device_number, const std::string& port_path,
                                                           util::TaskClock& clock) {
    return std::make_unique<SvbonySv242FocuserDriver>(device_number, port_path, util::ConnectionResolver<std::string>{},
                                                      clock);
}

std::unique_ptr<FocuserDriver> create_svbony_sv242_focuser_deferred(int device_number,
                                                                    util::ConnectionResolver<std::string> resolver,
                                                                    util::TaskClock& clock) {
    if (!resolver) throw AlpacaException("SV242: a connection resolver is required", AlpacaError::InvalidValue);
    return std::make_unique<SvbonySv242FocuserDriver>(device_number, std::string{}, std::move(resolver), clock);
}

std::string resolve_svbony_sv242_port(int index, const catalog::AttachedDeviceRoots& roots) {
    const auto ports = enumerate_sv242_ports(roots);
    if (ports.empty()) {
        throw AlpacaException(util::serial_auto_detect_failed_message("SVBONY SV242"), AlpacaError::NotConnected);
    }
    if (index < 0 || index >= static_cast<int>(ports.size())) {
        throw AlpacaException(
            "SV242 index " + std::to_string(index) + " out of range (detected " + std::to_string(ports.size()) + ")",
            AlpacaError::InvalidValue);
    }
    return ports[static_cast<std::size_t>(index)].port_path;
}

std::unique_ptr<FocuserDriver> create_svbony_sv242_focuser_by_index(int device_number, int index,
                                                                    const catalog::AttachedDeviceRoots& roots) {
    return create_svbony_sv242_focuser_deferred(device_number,
                                                [index, roots] { return resolve_svbony_sv242_port(index, roots); });
}

}  // namespace alpacacore::vendor::svbony
