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

// Signals to one thread, to test a wait that a signal interrupts (#4069).

#include <pthread.h>
#include <signal.h>

#include <chrono>
#include <thread>

namespace alpacacore::test {

/// While it lives, the thread that made it gets a signal every 5 ms. The handler has no SA_RESTART, so poll() and
/// recv() in that thread fail with EINTR.
class SignalStorm {
public:
    SignalStorm() {
        struct sigaction interrupt {};
        interrupt.sa_handler = [](int) {};
        sigemptyset(&interrupt.sa_mask);
        sigaction(SIGUSR1, &interrupt, &previous_);
        sender_ = std::jthread([target = pthread_self()](const std::stop_token& stop) {
            while (!stop.stop_requested()) {
                pthread_kill(target, SIGUSR1);
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        });
    }
    ~SignalStorm() {
        sender_ = {};  // stops and joins: no signal comes after the old handler is back
        sigaction(SIGUSR1, &previous_, nullptr);
    }
    SignalStorm(const SignalStorm&) = delete;
    SignalStorm& operator=(const SignalStorm&) = delete;

private:
    struct sigaction previous_ {};
    std::jthread sender_;
};

}  // namespace alpacacore::test
