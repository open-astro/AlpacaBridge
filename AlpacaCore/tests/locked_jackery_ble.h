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

#include <alpacacore/vendor/jackery/jackery_ble.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace alpacacore::test {

/**
 * Thread-safe decorator over any JackeryBle (decision 0015): every forward takes one mutex, the way one sd_bus
 * connection is used by one thread at a time. Same shape as LockedAstroasisHidTransport: it owns the inner seam,
 * because JackeryLink owns its JackeryBle through unique_ptr and a Bluetooth session is per-unit state. Tests that
 * need to see the inner keep the shared FakeJackeryUnit (fake_jackery_ble.h).
 *
 * The mutex is a leaf above the FakeJackeryUnit mutex (the inner seam never calls back into this interface). It is
 * held across a connect hold, as a real sd-bus wait is held by its one caller: only the link that owns this
 * decorator ever reaches it, under its own I/O lock, so nothing else waits on it.
 */
class LockedJackeryBle final : public vendor::jackery::JackeryBle {
public:
    explicit LockedJackeryBle(std::unique_ptr<vendor::jackery::JackeryBle> inner) : inner_(std::move(inner)) {}

    void start_scan(const std::atomic<bool>* cancel) override {
        std::lock_guard<std::mutex> lock(mutex_);
        inner_->start_scan(cancel);
    }
    std::optional<vendor::jackery::BleAdvert> next_advert(std::chrono::steady_clock::time_point deadline,
                                                          const std::atomic<bool>* cancel) override {
        std::lock_guard<std::mutex> lock(mutex_);
        return inner_->next_advert(deadline, cancel);
    }
    void stop_scan() noexcept override {
        std::lock_guard<std::mutex> lock(mutex_);
        inner_->stop_scan();
    }
    std::uint16_t connect(const std::string& address, std::chrono::steady_clock::time_point deadline,
                          const std::atomic<bool>* cancel) override {
        std::lock_guard<std::mutex> lock(mutex_);
        return inner_->connect(address, deadline, cancel);
    }
    void write(std::span<const std::uint8_t> bytes) override {
        std::lock_guard<std::mutex> lock(mutex_);
        inner_->write(bytes);
    }
    std::vector<std::vector<std::uint8_t>> read(std::chrono::steady_clock::time_point deadline) override {
        std::lock_guard<std::mutex> lock(mutex_);
        return inner_->read(deadline);
    }
    void disconnect() noexcept override {
        std::lock_guard<std::mutex> lock(mutex_);
        inner_->disconnect();
    }

private:
    std::unique_ptr<vendor::jackery::JackeryBle> inner_;
    std::mutex mutex_;
};

}  // namespace alpacacore::test
