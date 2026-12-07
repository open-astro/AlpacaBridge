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

#include <pthread.h>

#include <utility>

#include "driver_rig.h"

namespace alpacacore::test {

// Observe or pause a mutex acquisition on the calling test thread only.
struct QhyMutexWatch;
inline thread_local QhyMutexWatch* qhy_mutex_watch = nullptr;

struct QhyMutexWatch {
    explicit QhyMutexWatch(pthread_mutex_t* state_lock = nullptr, alpacacore::test::Latch* pause = nullptr)
        : state_lock(state_lock), pause(pause), previous(std::exchange(qhy_mutex_watch, this)) {}
    QhyMutexWatch(const QhyMutexWatch&) = delete;
    QhyMutexWatch& operator=(const QhyMutexWatch&) = delete;
    ~QhyMutexWatch() { qhy_mutex_watch = previous; }

    pthread_mutex_t* state_lock;
    alpacacore::test::Latch* pause;
    QhyMutexWatch* previous;
    pthread_mutex_t* last_lock = nullptr;
    pthread_mutex_t* before_second_state_lock = nullptr;
    pthread_mutex_t* before_last_state_lock = nullptr;
    pthread_mutex_t* counted_lock = nullptr;
    int state_lock_entries = 0;
    int counted_lock_entries = 0;
};

}  // namespace alpacacore::test
