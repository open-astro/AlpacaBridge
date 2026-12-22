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

#include <libusb-1.0/libusb.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace alpacacore::vendor::qhy::detail {

/// A device on USB: its bus and device number, as libusb reports them. A replugged device gets a new number.
struct UsbAddress {
    std::uint8_t bus = 0;
    std::uint8_t device = 0;
    bool operator==(const UsbAddress&) const = default;
};

/// Keeps the SDK's unplug handling out of our SDK calls (issue #3878).
///
/// libqhyccd deletes its camera object on its own hotplug thread when the camera leaves USB, while a wheel call may
/// still be using it (SIGSEGV). Our own libusb callback, which libusb runs before the SDK's, calls device_left(): it
/// refuses new calls on that camera, cancels a frame download in progress (as the SDK's own unplug code does) and waits
/// for the calls in progress, and only then does the SDK's callback run.
///
/// All state is behind one mutex, a leaf: nothing is called with it held. It is held only for bookkeeping, so enter()
/// and left() never wait on a device or on the SDK.
class UnplugGate {
public:
    /// One physical open of a camera. Shared by the handle table, the calls in progress and the handle's deleter.
    struct Open {
        std::string camera_id;
        void* handle = nullptr;             // what @p cancel_frame of device_left() gets
        std::optional<UsbAddress> address;  // unset: not known, so no unplug is ever matched to this open

    private:
        friend class UnplugGate;
        int calls = 0;  // in progress, a frame download not included
        int frames = 0;
        bool left = false;
        bool torn_down = false;
    };

    /// One SDK call in progress. False when the camera has left USB: the call must not be made.
    class Call {
    public:
        Call() = default;
        Call(Call&& other) noexcept
            : gate_(std::exchange(other.gate_, nullptr)),
              calls_(std::exchange(other.calls_, nullptr)),
              open_(std::move(other.open_)) {}
        Call(const Call&) = delete;
        Call& operator=(const Call&) = delete;
        Call& operator=(Call&&) = delete;
        ~Call() {
            if (gate_ != nullptr) gate_->leave(*calls_);
        }
        explicit operator bool() const { return gate_ != nullptr; }

    private:
        friend class UnplugGate;
        Call(UnplugGate& gate, int& calls, std::shared_ptr<Open> open)
            : gate_(&gate), calls_(&calls), open_(std::move(open)) {}
        UnplugGate* gate_ = nullptr;
        int* calls_ = nullptr;
        std::shared_ptr<Open> open_;  // keeps calls_ alive
    };

    void add(const std::shared_ptr<Open>& open) {
        std::lock_guard<std::mutex> lock(mutex_);
        std::erase_if(opens_, [](const auto& known) { return known.expired(); });
        if (std::ranges::any_of(leaving_, [&](const auto& address) { return open->address == address; })) {
            open->left = true;  // unplugged while it was being opened
        }
        opens_.push_back(open);
    }

    /// A call on one camera's handle.
    [[nodiscard]] Call enter(const std::shared_ptr<Open>& open) {
        std::lock_guard<std::mutex> lock(mutex_);
        return enter_locked(open, open->calls);
    }

    /// A frame download: as enter(), and device_left() cancels it instead of only waiting for it.
    [[nodiscard]] Call enter_frame(const std::shared_ptr<Open>& open) {
        std::lock_guard<std::mutex> lock(mutex_);
        return enter_locked(open, open->frames);
    }

    /// A call that reads or changes the SDK's camera table (scan, open): every unplug waits for it, and it first waits,
    /// at most @p limit, for the SDK to finish tearing down a camera that left.
    [[nodiscard]] Call enter_table(std::chrono::milliseconds limit) {
        std::unique_lock<std::mutex> lock(mutex_);
        changed_.wait_for(lock, limit, [&] {
            return std::ranges::none_of(opens_, [](const auto& known) {
                const auto open = known.lock();
                return open && open->left && !open->torn_down;
            });
        });
        ++table_calls_;
        return Call(*this, table_calls_, nullptr);
    }

    /// Our own close of the camera. False when the SDK has already closed it itself: for a camera that left this waits
    /// for that, at most @p limit. A close we do make is a call in progress, also on a camera that left.
    [[nodiscard]] Call enter_close(const std::shared_ptr<Open>& open, std::chrono::milliseconds limit) {
        std::unique_lock<std::mutex> lock(mutex_);
        if (open->left && changed_.wait_for(lock, limit, [&] { return open->torn_down; })) return {};
        ++open->calls;
        return Call(*this, open->calls, open);
    }

    [[nodiscard]] bool left(const std::shared_ptr<Open>& open) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return open->left;
    }

    /// The device at @p address has left USB. Calls @p cancel_frame with the handle of each frame download on it, then
    /// returns true once no call uses the device, false when one still does after @p limit. Runs on the SDK's hotplug
    /// thread.
    template <typename CancelFrame>
    bool device_left(const UsbAddress& address, std::chrono::milliseconds limit, CancelFrame&& cancel_frame) {
        std::vector<void*> downloading;
        std::unique_lock<std::mutex> lock(mutex_);
        leaving_.push_back(address);  // add() marks an open that is still being made
        for (const auto& known : opens_) {
            const auto open = known.lock();
            if (open && open->address == address) {
                open->left = true;
                if (open->frames > 0) downloading.push_back(open->handle);
            }
        }
        lock.unlock();
        for (void* handle : downloading) {
            cancel_frame(handle);
        }
        lock.lock();
        const bool drained = changed_.wait_for(lock, limit, [&] {
            return table_calls_ == 0 && std::ranges::none_of(opens_, [&](const auto& known) {
                       const auto open = known.lock();
                       return open && open->address == address && open->calls + open->frames > 0;
                   });
        });
        std::erase(leaving_, address);
        return drained;
    }

    /// The SDK has finished tearing down the camera @p camera_id.
    void torn_down(const std::string& camera_id) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (const auto& known : opens_) {
                const auto open = known.lock();
                if (open && open->left && open->camera_id == camera_id) open->torn_down = true;
            }
        }
        changed_.notify_all();
    }

private:
    Call enter_locked(const std::shared_ptr<Open>& open, int& calls) {
        if (open->left) return {};
        ++calls;
        return Call(*this, calls, open);
    }

    void leave(int& calls) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            --calls;
        }
        changed_.notify_all();
    }

    mutable std::mutex mutex_;
    std::condition_variable changed_;
    std::vector<std::weak_ptr<Open>> opens_;
    std::vector<UsbAddress> leaving_;  // the devices device_left() is waiting for
    int table_calls_ = 0;
};

/// The libusb calls the gate needs, taken from the library libqhyccd itself uses. They are looked up at run time, not
/// linked: libSVBCameraSDK.a carries its own libusb, and a linked call could resolve to that copy (#1211).
struct LibusbCalls {
    decltype(&libusb_hotplug_register_callback) register_callback = nullptr;
    decltype(&libusb_hotplug_deregister_callback) deregister_callback = nullptr;
    decltype(&libusb_get_device) get_device = nullptr;
    decltype(&libusb_get_bus_number) get_bus_number = nullptr;
    decltype(&libusb_get_device_address) get_device_address = nullptr;

    [[nodiscard]] bool complete() const {
        return register_callback != nullptr && deregister_callback != nullptr && get_device != nullptr &&
               get_bus_number != nullptr && get_device_address != nullptr;
    }

    [[nodiscard]] UsbAddress address_of(libusb_device* device) const {
        // Only for a complete() table: the callback that calls this is registered with nothing less.
        return {get_bus_number(device), get_device_address(device)};  // NOLINT(clang-analyzer-core.CallAndMessage)
    }
};

/// Empty when libusb is not loaded in this process.
LibusbCalls loaded_libusb();

}  // namespace alpacacore::vendor::qhy::detail
