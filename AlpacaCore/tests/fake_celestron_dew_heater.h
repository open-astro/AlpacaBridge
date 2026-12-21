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

#include <alpacacore/vendor/celestron/celestron_cgx_protocol.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_protocol.h>
#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "fake_pty_write.h"

namespace alpacacore::test {

// Celestron Smart DewHeater Controller 2x on its USB port: AUX device 0xBB (identity: version, model) and 0x17
// (the port controller), answering the commands the real controller answered when probed (2026-11-30). The
// default state is the captured one: heater 1 auto, aggression 3, level 255, 17.64 W, thermistor at 47.730 C;
// heater 2 auto, aggression 1, level 0, 0 W, no thermistor; the 12 V port on at 11.669 V; ambient 23.123 C,
// dew point 18.581 C, 75 %; input 11.669 V, 1.587 A. Replies carry source = the request's destination. A set
// command (0x14, 0x16, 0x17) acks with an empty payload; 0x16 sets auto and the aggression and keeps the level,
// 0x17 sets manual and the level and keeps the aggression. Unknown commands, malformed set requests and other
// destinations get no reply, as on the bus; requests() records every well-formed frame, answered or not.
// act_as_cgx(true) turns the fake into a CGX mount's USB port: it answers only the motor controllers 0x10 and
// 0x11 and stays silent at 0xBB and 0x17, so the identity check and the auto-detect probe have something to
// reject.
// set_thermal_model() puts the ring temperatures on a thermal model of the measured ring (step test 2026-12-03:
// two parallel first-order lags above ambient), advanced only by step_thermal(); set_environment() sets the
// ambient, dew point and humidity the controller reports.
// KNOWN PARITY GAPS: power draw follows the level at once (the hardware settles 1 to 2 s later); the draw is
// level / 255 x 17.6 W in manual and a flat 17.6 W in auto at any aggression (the hardware showed about 17.7 W
// at aggression 0, and the captured 17.64 W stays until the port is first changed), and only for a port with a
// heater attached (heater 1 by default, heater 2 none); with a thermal model set it is 0.184 W per manual percent
// and 18.4 W in auto, as measured; the real auto loop's dependence on ambient, dew point and the thermistor is not
// modelled; the 12 V port draws 0 W and its voltage follows the input only as on or off; the input current is a
// fixed value, and without a thermal model so is the thermistor temperature (47.730 C); the model's ring follows a
// change of ambient at once and the dew point is never derived from ambient and humidity; port layouts other
// than heater, heater, 12 V (the X4 variable port) report their type byte but have no behaviour; the
// extended-current-limit, power-enable, self-heater and LED commands are read-only constants (0x01, 0x03, 0x13,
// 0x15, 0x19, 0x20, 0x21 are silent); a CGX mount's own answers are a bare version only.
class FakeCelestronDewHeater {
public:
    FakeCelestronDewHeater() : pty_("FakeCelestronDewHeater"), worker_([this] { run(); }) {}
    ~FakeCelestronDewHeater() {
        stop_.store(true);
        gate_cv_.notify_all();
        if (worker_.joinable()) worker_.join();
    }

    FakeCelestronDewHeater(const FakeCelestronDewHeater&) = delete;
    FakeCelestronDewHeater& operator=(const FakeCelestronDewHeater&) = delete;

    bool ok() const { return pty_.master_fd() >= 0; }
    std::string slave_path() const { return pty_.slave_path(); }
    // A USB unplug: the worker stops (a held gate included) and the pty master closes, so the driver's poll sees a
    // hangup and its reads end at once from here on (PtyPair::sever()). Not reversible.
    void sever_link() {
        stop_.store(true);
        gate_cv_.notify_all();
        if (worker_.joinable()) worker_.join();
        pty_.sever();
    }

    // Unsolicited AUX bus traffic ahead of an identity reply, while the request gate holds the controller.
    bool send_bus_bytes(const std::vector<std::uint8_t>& bytes) {
        return pty_write_bounded(pty_.master_fd(), reinterpret_cast<const char*>(bytes.data()), bytes.size(), stop_) ==
               bytes.size();
    }

    void set_muted(bool muted) { muted_.store(muted); }
    // The next `times` requests with this command get no reply (lost frames).
    void drop_next_reply(std::uint8_t command, int times = 1) {
        std::lock_guard<std::mutex> lock(mutex_);
        drop_next_ = command;
        drop_times_ = times;
    }
    // Shorten the next emitted payload for this command while keeping its AUX frame valid.
    void truncate_next_reply(std::uint8_t command, std::size_t size) {
        std::lock_guard<std::mutex> lock(mutex_);
        truncation_.emplace(command, size);
    }

    // The model byte GET_MODEL reports: 1 = X2, 2 = X4.
    void set_model(int model) {
        std::lock_guard<std::mutex> lock(mutex_);
        model_ = static_cast<std::uint8_t>(model);
    }
    // A heater's thermistor: present adds the 4-byte ring temperature to GET_DH_PORT_INFO.
    void set_thermistor(int port, bool present) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (valid_port(port)) ports_[static_cast<std::size_t>(port)].thermistor = present;
    }
    // A shorted heater reports mode 0xFF; a shorted power port sets its shorted byte.
    void set_shorted(int port, bool shorted) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (valid_port(port)) ports_[static_cast<std::size_t>(port)].shorted = shorted;
    }
    // The type/number byte of each port, in index order (GET_NUMBER_OF_PORTS is its size, at most 8). A high
    // nibble of 0 is a dew heater port. Ports past the default three start as an enabled power port.
    void set_port_layout(std::vector<std::uint8_t> layout) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (layout.size() > ports_.size()) layout.resize(ports_.size());
        layout_ = std::move(layout);
    }
    // No ambient sensor: -50.000 C and 0 % (the sentinel the controller reports).
    void set_ambient_absent(bool absent) {
        std::lock_guard<std::mutex> lock(mutex_);
        ambient_absent_ = absent;
    }
    // The ring temperature, the ambient sensor and the dew point the controller reports. Humidity 0 with ambient
    // -50 C is the absent sensor's sentinel (set_ambient_absent() overrides all three).
    void set_environment(double ambient_c, double dew_point_c, int humidity_pct) {
        std::lock_guard<std::mutex> lock(mutex_);
        ambient_c_ = ambient_c;
        dew_point_c_ = dew_point_c;
        humidity_pct_ = static_cast<std::uint8_t>(std::clamp(humidity_pct, 0, 100));
    }

    // The ring thermal model: rise above ambient = gain x watts x (fast_share x lag(fast_tau) + (1 - fast_share) x
    // lag(slow_tau)), each lag a first-order relaxation advanced by step_thermal(). Setting a model puts every ring
    // at ambient. The no-argument form is the measured EdgeHD ring on Heater 1 (step test 2026-12-03): 1.65 C/W,
    // 44 % with tau 20 s (the ring) and 56 % with tau 325 s (the corrector and tube it is clamped to).
    struct ThermalModel {
        double gain_c_per_w;
        double fast_share;
        double fast_tau_s;
        double slow_tau_s;
    };
    static constexpr ThermalModel kMeasuredThermalModel{
        .gain_c_per_w = 1.65, .fast_share = 0.44, .fast_tau_s = 20.0, .slow_tau_s = 325.0};
    void set_thermal_model() { set_thermal_model(kMeasuredThermalModel); }
    // A single first-order lag.
    void set_thermal_model(double gain_c_per_w, double tau_s) {
        set_thermal_model(
            ThermalModel{.gain_c_per_w = gain_c_per_w, .fast_share = 1.0, .fast_tau_s = tau_s, .slow_tau_s = tau_s});
    }
    void set_thermal_model(double gain_c_per_w, double fast_share, double fast_tau_s, double slow_tau_s) {
        set_thermal_model(ThermalModel{.gain_c_per_w = gain_c_per_w,
                                       .fast_share = fast_share,
                                       .fast_tau_s = fast_tau_s,
                                       .slow_tau_s = slow_tau_s});
    }
    void set_thermal_model(const ThermalModel& model) {
        std::lock_guard<std::mutex> lock(mutex_);
        thermal_ = model;
        for (auto& port : ports_) port.fast_c = port.slow_c = 0.0;
    }
    // A ring's temperature now, split between the lags as a steady state would be. Needs a thermal model.
    void set_ring_temperature(int port, double ring_c) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!thermal_ || !valid_port(port)) return;
        const double rise = ring_c - ambient_c_;
        ports_[static_cast<std::size_t>(port)].fast_c = thermal_->fast_share * rise;
        ports_[static_cast<std::size_t>(port)].slow_c = (1.0 - thermal_->fast_share) * rise;
    }
    // Advances every ring by `dt` at the draw each port has now. Needs a thermal model.
    void step_thermal(std::chrono::duration<double> dt) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!thermal_) return;
        const double fast = 1.0 - std::exp(-dt.count() / thermal_->fast_tau_s);
        const double slow = 1.0 - std::exp(-dt.count() / thermal_->slow_tau_s);
        for (auto& port : ports_) {
            const double rise = thermal_->gain_c_per_w * heater_watts(port);
            port.fast_c += (thermal_->fast_share * rise - port.fast_c) * fast;
            port.slow_c += ((1.0 - thermal_->fast_share) * rise - port.slow_c) * slow;
        }
    }

    // While held, the poll answers (0x00, 0x11, 0x12, 0x18) repeat the reply each request had when the hold began
    // (taken at its first request), whatever a set command changes meanwhile.
    void hold_values(bool hold) {
        std::lock_guard<std::mutex> lock(mutex_);
        held_ = hold;
        frozen_.clear();
    }
    // A CGX mount's USB port instead of the controller; see the class comment.
    void act_as_cgx(bool cgx) { cgx_.store(cgx); }

    // One-shot: the next request with this command is held unanswered until release_gate(), so a test can act while
    // the driver waits on that reply; it is recorded in requests() when the gate opens. wait_gate_reached() reports
    // when it arrived.
    void gate_next(std::uint8_t command) {
        std::lock_guard<std::mutex> lock(gate_mutex_);
        gate_command_ = command;
        gate_reached_ = false;
        gate_open_ = false;
    }
    bool wait_gate_reached(std::chrono::milliseconds bound) {
        std::unique_lock<std::mutex> lock(gate_mutex_);
        return gate_cv_.wait_for(lock, bound, [this] { return gate_reached_; });
    }
    void release_gate() {
        {
            std::lock_guard<std::mutex> lock(gate_mutex_);
            gate_open_ = true;
        }
        gate_cv_.notify_all();
    }

    int count(std::uint8_t command) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return static_cast<int>(std::count_if(requests_.begin(), requests_.end(),
                                              [command](const auto& frame) { return frame.command == command; }));
    }
    // Blocks until at least `n` requests have been recorded, or `bound` of real time passes; whether they were.
    bool wait_for_requests(std::size_t n, std::chrono::milliseconds bound) const {
        std::unique_lock<std::mutex> lock(mutex_);
        return requests_cv_.wait_for(lock, bound, [this, n] { return requests_.size() >= n; });
    }

    std::vector<alpacacore::vendor::celestron::AuxFrame> requests() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return requests_;
    }

private:
    struct Port {
        bool automatic = true;  // dew heater: auto or manual
        std::uint8_t aggression = 0;
        std::uint8_t level = 0;
        bool thermistor = false;
        bool shorted = false;
        bool attached = false;       // a heater is plugged in, so the port draws power
        bool captured_draw = false;  // still the captured 17.64 W, until the first set command on the port
        bool enabled = true;         // power port
        double fast_c = 0.0;         // thermal model: the ring's rise above ambient, fast and slow lags
        double slow_c = 0.0;
    };

    static constexpr double kFullWatts = 17.6;
    static constexpr double kCapturedWatts = 17.64;
    static constexpr double kModelWattsPerPercent = 0.184;  // step test: 5.52 W at Manual 30 %

    bool valid_port(int port) const { return port >= 0 && static_cast<std::size_t>(port) < ports_.size(); }
    bool in_layout(std::size_t index) const { return index < layout_.size(); }
    bool is_dew(std::size_t index) const { return in_layout(index) && (layout_[index] >> 4) == 0; }

    void run() {
        std::vector<std::uint8_t> buffer;
        while (!stop_.load()) {
            struct pollfd descriptor {};
            descriptor.fd = pty_.master_fd();
            descriptor.events = POLLIN;
            if (::poll(&descriptor, 1, 20) <= 0 || (descriptor.revents & POLLIN) == 0) continue;
            std::uint8_t bytes[128];
            const ssize_t count = ::read(pty_.master_fd(), bytes, sizeof(bytes));
            if (count <= 0) continue;
            buffer.insert(buffer.end(), bytes, bytes + count);
            process(buffer);
        }
    }

    bool answers(std::uint8_t destination) const {
        if (cgx_.load()) return destination == 0x10 || destination == 0x11;
        return destination == alpacacore::vendor::celestron::dew::kIdentity ||
               destination == alpacacore::vendor::celestron::dew::kPorts;
    }

    void process(std::vector<std::uint8_t>& buffer) {
        using alpacacore::vendor::celestron::AuxFrame;
        using alpacacore::vendor::celestron::decode_aux_frame;
        using alpacacore::vendor::celestron::encode_aux_frame;
        while (!buffer.empty()) {
            buffer.erase(buffer.begin(), std::find(buffer.begin(), buffer.end(), 0x3b));
            if (buffer.size() < 2) return;
            const std::size_t size = static_cast<std::size_t>(buffer[1]) + 3;
            if (size < 6 || size > 32) {
                buffer.erase(buffer.begin());
                continue;
            }
            if (buffer.size() < size) return;
            AuxFrame request;
            try {
                request = decode_aux_frame(std::span<const std::uint8_t>(buffer.data(), size));
            } catch (const std::invalid_argument&) {
                buffer.erase(buffer.begin());
                continue;
            }
            buffer.erase(buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(size));
            // Every well-formed frame is recorded, whatever its destination, so a test sees what a probe sent
            // to a device that stays silent. An answered request is recorded once its gate (if any) opens.
            if (!answers(request.destination)) {
                record(request);
                continue;
            }
            hold_at_gate(request.command);
            auto payload = respond(request);
            if (!payload || muted_.load() || take_drop(request.command)) continue;
            truncate_if_requested(request.command, *payload);
            const auto bytes = encode_aux_frame(AuxFrame{.source = request.destination,
                                                         .destination = request.source,
                                                         .command = request.command,
                                                         .payload = *payload});
            static_cast<void>(
                pty_write_bounded(pty_.master_fd(), reinterpret_cast<const char*>(bytes.data()), bytes.size(), stop_));
        }
    }

    // Bounded by stop_, so a test that never releases cannot hang the destructor.
    void hold_at_gate(std::uint8_t command) {
        std::unique_lock<std::mutex> lock(gate_mutex_);
        if (gate_command_ != command) return;
        gate_command_.reset();
        gate_reached_ = true;
        gate_cv_.notify_all();
        while (!gate_open_ && !stop_.load()) gate_cv_.wait_for(lock, std::chrono::milliseconds(20));
    }

    void record(const alpacacore::vendor::celestron::AuxFrame& request) {
        std::lock_guard<std::mutex> lock(mutex_);
        requests_.push_back(request);
        requests_cv_.notify_all();
    }

    bool take_drop(std::uint8_t command) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (drop_next_ != command) return false;
        if (--drop_times_ <= 0) drop_next_.reset();
        return true;
    }

    void truncate_if_requested(std::uint8_t command, std::vector<std::uint8_t>& payload) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!truncation_ || truncation_->first != command) return;
        payload.resize(std::min(payload.size(), truncation_->second));
        truncation_.reset();
    }

    static void put_be(std::vector<std::uint8_t>& out, std::uint32_t value, int bytes) {
        for (int shift = (bytes - 1) * 8; shift >= 0; shift -= 8)
            out.push_back(static_cast<std::uint8_t>(value >> shift));
    }
    // A temperature as the controller's big-endian signed millidegrees.
    static std::uint32_t milli(double celsius) {
        return static_cast<std::uint32_t>(static_cast<std::int32_t>(std::lround(celsius * 1000.0)));
    }
    static std::uint32_t centi_watts(double watts) { return static_cast<std::uint32_t>(std::lround(watts * 100.0)); }

    double heater_watts(const Port& port) const {
        if (!port.attached || port.shorted) return 0.0;
        if (thermal_) {
            const int percent =
                port.automatic ? 100 : alpacacore::vendor::celestron::dew::percent_from_level(port.level);
            return kModelWattsPerPercent * percent;
        }
        if (port.captured_draw) return kCapturedWatts;
        return port.automatic ? kFullWatts : port.level / 255.0 * kFullWatts;
    }

    // Reads that a hold freezes.
    static bool is_poll(std::uint8_t command) {
        return command == 0x00 || command == 0x11 || command == 0x12 || command == 0x18;
    }

    std::optional<std::vector<std::uint8_t>> respond(const alpacacore::vendor::celestron::AuxFrame& request) {
        std::lock_guard<std::mutex> lock(mutex_);
        requests_.push_back(request);
        requests_cv_.notify_all();
        if (cgx_.load())
            return request.command == 0xFE ? std::optional(std::vector<std::uint8_t>{7, 11, 0x0b, 0xb8}) : std::nullopt;
        const auto key =
            std::make_pair(request.command, request.payload.empty() ? std::uint8_t{0} : request.payload[0]);
        if (held_ && is_poll(request.command)) {
            if (const auto found = frozen_.find(key); found != frozen_.end()) return found->second;
        }
        auto out = compute(request);
        if (held_ && is_poll(request.command) && out) frozen_.emplace(key, *out);
        return out;
    }

    std::optional<std::vector<std::uint8_t>> compute(const alpacacore::vendor::celestron::AuxFrame& request) {
        using alpacacore::vendor::celestron::dew::kIdentity;
        using alpacacore::vendor::celestron::dew::kPorts;
        std::vector<std::uint8_t> out;
        const auto& p = request.payload;
        if (request.destination == kIdentity) {
            if (request.command == 0xFE && p.empty()) return std::vector<std::uint8_t>{0x01, 0x01, 0x04, 0xf6};
            if (request.command == 0x05 && p.empty()) return std::vector<std::uint8_t>{model_, 0x07};
            return std::nullopt;
        }
        if (request.destination != kPorts) return std::nullopt;
        switch (request.command) {
            case 0xFE:
                return p.empty() ? std::optional(std::vector<std::uint8_t>{0x01, 0x00}) : std::nullopt;
            case 0x00:
                if (!p.empty()) return std::nullopt;
                return std::vector<std::uint8_t>{0x2d, 0x95, 0x06, 0x33, 0x00, 0x00};  // 11.669 V, 1.587 A, ok
            case 0x02:
                return p.empty() ? std::optional(std::vector<std::uint8_t>{0x01}) : std::nullopt;
            case 0x04:
                return p.empty() ? std::optional(std::vector<std::uint8_t>{0x13, 0x88, 0x27, 0x10}) : std::nullopt;
            case 0x1a:
                return p.empty() ? std::optional(std::vector<std::uint8_t>{0x00}) : std::nullopt;
            case 0x10:
                if (!p.empty()) return std::nullopt;
                return std::vector<std::uint8_t>{static_cast<std::uint8_t>(layout_.size())};
            case 0x11: {
                if (p.size() != 1 || !in_layout(p[0])) return std::nullopt;
                const auto& port = ports_[p[0]];
                out.push_back(layout_[p[0]]);
                if (is_dew(p[0])) return out;
                out.push_back(port.enabled ? 1 : 0);
                out.push_back(port.shorted ? 1 : 0);
                put_be(out, 0, 2);
                put_be(out, port.enabled ? 11669 : 0, 2);
                return out;
            }
            case 0x12: {
                if (p.size() != 1 || !is_dew(p[0])) return std::nullopt;
                const auto& port = ports_[p[0]];
                out.push_back(layout_[p[0]] & 0x0F);
                out.push_back(port.shorted ? 0xFF : (port.automatic ? 1 : 0));
                out.push_back(port.level);
                put_be(out, centi_watts(heater_watts(port)), 2);
                out.push_back(port.aggression);
                if (port.thermistor) put_be(out, milli(thermal_ ? ambient_c_ + port.fast_c + port.slow_c : 47.730), 4);
                return out;
            }
            case 0x14:
                if (p.size() != 2 || !in_layout(p[0]) || is_dew(p[0])) return std::nullopt;
                ports_[p[0]].enabled = p[1] != 0;
                return out;
            case 0x16:
                if (p.size() != 2 || !is_dew(p[0])) return std::nullopt;
                ports_[p[0]].automatic = true;
                ports_[p[0]].aggression = p[1];
                ports_[p[0]].captured_draw = false;
                return out;
            case 0x17:
                if (p.size() != 2 || !is_dew(p[0])) return std::nullopt;
                ports_[p[0]].automatic = false;
                ports_[p[0]].level = p[1];
                ports_[p[0]].captured_draw = false;
                return out;
            case 0x18: {
                if (!p.empty()) return std::nullopt;
                put_be(out, milli(ambient_absent_ ? -50.0 : ambient_c_), 4);
                put_be(out, milli(dew_point_c_), 4);
                out.push_back(ambient_absent_ ? 0 : humidity_pct_);
                return out;
            }
            default:
                return std::nullopt;
        }
    }

    mutable std::mutex mutex_;
    mutable std::condition_variable requests_cv_;
    std::array<Port, 8> ports_ = [] {
        std::array<Port, 8> ports{};
        ports[0] = {.automatic = true,
                    .aggression = 3,
                    .level = 255,
                    .thermistor = true,
                    .attached = true,
                    .captured_draw = true};
        ports[1] = {.automatic = true, .aggression = 1, .level = 0};
        return ports;
    }();
    std::vector<std::uint8_t> layout_{0x01, 0x02, 0x11};
    std::uint8_t model_ = 1;
    bool ambient_absent_ = false;
    double ambient_c_ = 23.123;
    double dew_point_c_ = 18.581;
    std::uint8_t humidity_pct_ = 75;
    std::optional<ThermalModel> thermal_;
    bool held_ = false;
    std::map<std::pair<std::uint8_t, std::uint8_t>, std::vector<std::uint8_t>> frozen_;
    std::optional<std::uint8_t> drop_next_;
    int drop_times_ = 0;
    std::optional<std::pair<std::uint8_t, std::size_t>> truncation_;
    std::vector<alpacacore::vendor::celestron::AuxFrame> requests_;
    std::mutex gate_mutex_;
    std::condition_variable gate_cv_;
    std::optional<std::uint8_t> gate_command_;
    bool gate_reached_ = false;
    bool gate_open_ = false;
    std::atomic<bool> muted_{false};
    std::atomic<bool> cgx_{false};
    std::atomic<bool> stop_{false};
    PtyPair pty_;
    std::thread worker_;
};

}  // namespace alpacacore::test
