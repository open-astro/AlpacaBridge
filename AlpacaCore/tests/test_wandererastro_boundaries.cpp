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

#include <alpacacore/util/serial_link.h>
#include <alpacacore/vendor/wandererastro/wandererastro_box_protocol_wrapper.h>
#include <alpacacore/vendor/wandererastro/wandererastro_covercalibrator_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_filterwheel_protocol_wrapper.h>
#include <alpacacore/vendor/wandererastro/wandererastro_protocol_wrapper.h>
#include <alpacacore/vendor/wandererastro/wandererastro_rotator_protocol_wrapper.h>
#include <pthread.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "pty_responder.h"
#include "wandererastro_streamer_helpers.h"

namespace {

using SteadyClock = std::chrono::steady_clock;
using NowHook = std::function<SteadyClock::time_point()>;
using UnlockHook = std::function<void()>;

// The test executable links these wrappers only on the matching libstdc++ ABI.
// A hook affects one thread and is consumed before it runs, so its real-time
// waits and mutex operations still use the original functions.
thread_local const NowHook* next_now = nullptr;
thread_local const UnlockHook* after_unlock = nullptr;

}  // namespace

SteadyClock::time_point real_steady_now() noexcept asm("__real__ZNSt6chrono3_V212steady_clock3nowEv");
SteadyClock::time_point wrap_steady_now() noexcept asm("__wrap__ZNSt6chrono3_V212steady_clock3nowEv");
SteadyClock::time_point wrap_steady_now() noexcept {
    if (const auto* hook = std::exchange(next_now, nullptr)) return (*hook)();
    return real_steady_now();
}

extern "C" int __real_pthread_mutex_unlock(pthread_mutex_t*) noexcept;
extern "C" int __wrap_pthread_mutex_unlock(pthread_mutex_t* mutex) noexcept {
    const int rc = __real_pthread_mutex_unlock(mutex);
    if (const auto* hook = std::exchange(after_unlock, nullptr)) (*hook)();
    return rc;
}

namespace {

using namespace std::chrono_literals;
namespace wanderer = alpacacore::vendor::wandererastro;
namespace rig = alpacacore::test;
namespace streams = alpacacore::test::wanderer;
namespace util = alpacacore::util;

constexpr auto kCoverFrame = "WandererCoverV4ProA20240301A10.0A270.0A10.0A12.5A0A0A0\n";
constexpr auto kWheelFrame = "WSFW368A20260124A3A\n";
constexpr auto kBoxFrame =
    "ZXWBProV3A20250410A-127.00A-127.00A-127.00A45.20A21.30A1.50A0.20A0.30A13.10A1A1A1A1A1A1A0A0A0A1A1A120A\n";

// The stream session reads TaskClock when it resets link health, before the
// handshake reads anything. The next two caller-side reads of the real clock
// are the handshake's start and its first deadline check, which lands exactly
// on the deadline once a whole frame waits on the wire. The clock then holds at
// the deadline for the next reads, so a handshake that read on at its deadline
// would land that frame and connect.
class ConnectBoundaryClock final : public util::TaskClock {
public:
    clock::time_point now() const override {
        if (std::this_thread::get_id() == caller_ && !armed_) {
            armed_ = true;
            next_now = &start_;
        }
        return clock::time_point{};
    }

    bool wait_for(std::unique_lock<std::mutex>& lock, std::condition_variable& cv, std::chrono::nanoseconds timeout,
                  const std::function<bool()>& pred) override {
        return real_.wait_for(lock, cv, timeout, pred);
    }

    void sleep_for(std::chrono::nanoseconds duration) override { real_.sleep_for(duration); }

    ~ConnectBoundaryClock() { next_now = nullptr; }

    std::function<bool()> frame_ready;
    bool saw_frame = false;

private:
    const std::thread::id caller_ = std::this_thread::get_id();
    mutable bool armed_ = false;
    util::RealTaskClock real_;
    const NowHook start_ = [this] {
        next_now = &expire_;
        return SteadyClock::time_point{};
    };
    const NowHook expire_ = [this] {
        saw_frame = rig::wait_until(frame_ready, 3s);
        held_samples_ = 1024;
        next_now = &hold_;
        return SteadyClock::time_point{} + 1s;
    };
    mutable unsigned held_samples_ = 0;
    const NowHook hold_ = [this] {
        if (--held_samples_ != 0) next_now = &hold_;
        return SteadyClock::time_point{} + 1s;
    };
};

template <typename Wrapper, typename Config>
void check_expired_connect(const char* frame) {
    ConnectBoundaryClock clock;
    rig::FakeSerialStreamer serial(frame, 20ms);
    Wrapper wrapper(clock);
    Config config;
    config.serial_port = serial.slave_path();
    config.serial_timeout_s = 1;
    // A whole frame written after the handshake flushed the port: the first call takes the count.
    long long sent_at_deadline = -1;
    clock.frame_ready = [&] {
        if (sent_at_deadline < 0) sent_at_deadline = serial.frames_sent();
        return serial.frames_sent() >= sent_at_deadline + 2;
    };
    rig::require_alpaca_error([&] { wrapper.connect(config); }, alpacacore::AlpacaError::NotConnected);
    CHECK(clock.saw_frame);
    CHECK_FALSE(wrapper.is_connected());
}

// Keep the clock samples in the scripted serial window coherent. The PTY
// bytes and poll timeouts stay real. Cap the override even if the device
// fails to reach the next marker, so the real move/read budget can still end.
thread_local SteadyClock::time_point serial_now;
thread_local unsigned remaining_samples = 0;
const NowHook serial_samples = [] {
    if (--remaining_samples != 0) next_now = &serial_samples;
    return serial_now;
};

void hold_serial_clock() {
    serial_now = SteadyClock::now();
    remaining_samples = 32;
    next_now = &serial_samples;
}

using ReadHook = std::function<void(char)>;
std::atomic<const ReadHook*> serial_read_hook{nullptr};

ssize_t read_and_notify(int fd, void* data, std::size_t size) {
    const auto count = ::read(fd, data, size);
    const auto* hook = serial_read_hook.load();
    if (count == 1 && hook) (*hook)(*static_cast<char*>(data));
    return count;
}

class ScopedSerialReadHook {
public:
    explicit ScopedSerialReadHook(const ReadHook& hook)
        : previous_(util::tty_read_syscall_for_testing().exchange(read_and_notify)) {
        serial_read_hook.store(&hook);
    }
    ~ScopedSerialReadHook() {
        serial_read_hook.store(nullptr);
        util::tty_read_syscall_for_testing().store(previous_);
    }
    ScopedSerialReadHook(const ScopedSerialReadHook&) = delete;
    ScopedSerialReadHook& operator=(const ScopedSerialReadHook&) = delete;

private:
    const util::TtyReadFn previous_;
};

class ScopedUnlockHook {
public:
    explicit ScopedUnlockHook(const UnlockHook& hook) { after_unlock = &hook; }
    ~ScopedUnlockHook() { after_unlock = nullptr; }
    ScopedUnlockHook(const ScopedUnlockHook&) = delete;
    ScopedUnlockHook& operator=(const ScopedUnlockHook&) = delete;
};

}  // namespace

TEST_CASE("WandererAstro CoverCalibrator Driver - CalibratorState rechecks a fault that becomes a lost link",
          "[wandererastro][covercalibrator][unit][fake][link-lost]") {
    rig::FakeTaskClock clock;
    rig::FakeSerialStreamer cover(kCoverFrame, 20ms);
    const auto port = cover.slave_path();
    auto driver = wanderer::create_wandererastro_covercalibrator(0, port, 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    cover.set_muted(true);
    REQUIRE(streams::drain_after_mute(cover, clock));
    REQUIRE(streams::advance_one_pass(clock, 10s + 1ms));
    REQUIRE(driver->get_link_fault() == "no status frame for 10 s");
    REQUIRE(driver->get_connected());

    bool released = false;
    const UnlockHook lose_serial = [&] {
        cover.sever_link();
        released = rig::wait_until([&] { return !util::is_serial_port_in_use(port); }, 3s);
    };
    const int code = rig::error_code_of([&] {
        // The first unlock comes from link_fault() after it copies the silence fault.
        const ScopedUnlockHook hook(lose_serial);
        (void)driver->get_calibrator_state();
    });
    CHECK(released);
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("WandererAstro Cover Protocol Wrapper - Connect stops polling at its exact deadline",
          "[wandererastro][covercalibrator][unit][fake]") {
    check_expired_connect<wanderer::WandererProtocolWrapper, wanderer::ConnectionConfig>(kCoverFrame);
}

TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - Connect stops polling at its exact deadline",
          "[wandererastro][filterwheel][unit][fake]") {
    check_expired_connect<wanderer::WandererFilterWheelProtocolWrapper, wanderer::FilterWheelConnectionConfig>(
        kWheelFrame);
}

TEST_CASE("WandererAstro Box Protocol Wrapper - an expired read window checks link health before reading again",
          "[wandererastro][switch][unit][fake][link-lost]") {
    rig::FakeTaskClock clock;
    rig::FakeSerialStreamer box(kBoxFrame, 20ms);
    std::atomic<std::optional<bool>> valid_at_next_byte;
    ReadHook receive;
    ScopedSerialReadHook hook(receive);
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    receive = [&](char ch) {
        if (valid_at_next_byte.load().has_value()) return;
        if (ch == '!') {
            hold_serial_clock();  // The delimiter immediately after this byte starts a new read window.
        } else if (ch == '?') {
            // Advance to the end of the wire window and make the cached frame stale.
            serial_now += 600ms;
            clock.advance(10s + 1ms);
        } else if (ch == '~') {
            next_now = nullptr;
            valid_at_next_byte.store(wrapper.get_state().valid);
        }
    };
    wanderer::BoxConnectionConfig config;
    config.serial_port = box.slave_path();
    wrapper.connect(config);
    REQUIRE(wrapper.get_state().valid);
    box.set_frame("!A?~A");
    const bool observed_next_byte = rig::wait_until([&] { return valid_at_next_byte.load().has_value(); }, 3s);
    // Closing the PTY also lets teardown finish if a broken read loop ignores its deadline.
    box.sever_link();
    REQUIRE(observed_next_byte);
    CHECK(valid_at_next_byte.load() == false);
}

TEST_CASE("WandererAstro Rotator Protocol Wrapper - an expired read window keeps the confirmed move report",
          "[wandererastro][rotator][unit][fake]") {
    rig::PtyResponder rotator([](const std::string& command) {
        return command.find("1500001") != std::string::npos ? "WandererRotatorMiniA20250101A0A0A0A" : "";
    });
    std::atomic<bool> monitoring{false};
    unsigned delimiters = 0;
    const ReadHook receive = [&](char ch) {
        if (!monitoring.load()) return;
        if (ch == 'A') {
            if (++delimiters == 1) {
                hold_serial_clock();
            } else {
                next_now = nullptr;
            }
        } else if (delimiters == 1 && ch == '2') {
            serial_now += 600ms;
        }
    };
    ScopedSerialReadHook hook(receive);
    wanderer::WandererRotatorProtocolWrapper wrapper;
    wanderer::RotatorConnectionConfig config;
    config.serial_port = rotator.slave_path();
    wrapper.connect(config);
    monitoring.store(true);
    wrapper.move_relative(2.0);
    rotator.push("1.0A2.0A");
    const bool finished = rig::wait_until([&] { return !wrapper.get_state().moving; }, 3s);
    if (!finished) rotator.unplug();  // Bound teardown if the monitor never leaves its read window.
    REQUIRE(finished);
    CHECK(wrapper.get_state().mechanical_angle == 1.0);
    CHECK_FALSE(wrapper.get_state().completion_missing);
}
