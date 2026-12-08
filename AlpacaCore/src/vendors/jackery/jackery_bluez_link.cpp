// STUB: replaced by bluez-adapter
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

// BluezJackeryBle: the BlueZ implementation of the JackeryBle seam (decision 0028), the only file in AlpacaCore that
// includes <systemd/sd-bus.h>. Published as the target's ALPACACORE_SDK_WRAPPER_SOURCES, so it also compiles into
// alpacacore_jackery_c_api_tests over the fake libsystemd (fake_jackery_bluez_bus.cpp).
//
// Foundation stub: every method throws BleError{Bus, "not implemented"} until the adapter lands.

#include <alpacacore/vendor/jackery/jackery_ble.h>

namespace alpacacore::vendor::jackery {

namespace {

[[noreturn]] void not_implemented() { throw BleError(BleFailure::Bus, "Jackery Bluetooth adapter not implemented"); }

class BluezJackeryBle final : public JackeryBle {
public:
    explicit BluezJackeryBle(BluezTiming timing) : timing_(timing) {}

    void start_scan() override { not_implemented(); }
    std::optional<BleAdvert> next_advert(std::chrono::steady_clock::time_point, const std::atomic<bool>*) override {
        not_implemented();
    }
    void stop_scan() noexcept override {}
    std::uint16_t connect(const std::string&, std::chrono::steady_clock::time_point,
                          const std::atomic<bool>*) override {
        not_implemented();
    }
    void write(std::span<const std::uint8_t>) override { not_implemented(); }
    std::vector<std::vector<std::uint8_t>> read(std::chrono::steady_clock::time_point) override { not_implemented(); }
    void disconnect() noexcept override {}

private:
    [[maybe_unused]] BluezTiming timing_;
};

}  // namespace

std::unique_ptr<JackeryBle> make_bluez_jackery_ble(BluezTiming timing) {
    return std::make_unique<BluezJackeryBle>(timing);
}

}  // namespace alpacacore::vendor::jackery
