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

// iOptron iGuider guide camera: the frame handoff between the stream worker and the exposure body (#3149). Each case
// runs on a frozen FakeTaskClock, so the worker's bounded wait for the body (kReadTimeout) never times out on its own:
// only the wake the driver owes it ends the wait. A held exposure body (the exposure spawn seam) lets a case hand a
// frame that no body takes.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/camera_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/ioptron/ioptron_iguider_camera_driver.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_iguider_v4l2.h"
#include "fake_task_clock.h"
#include "locked_iguider_v4l2.h"

namespace {

namespace ioptron = alpacacore::vendor::ioptron;
using alpacacore::CameraState;
using alpacacore::test::FakeIGuiderV4L2;
using alpacacore::test::wait_until;
using namespace std::chrono_literals;

// The exposure spawn seam: an armed gate holds the next body on its thread before it runs, until release() or until
// `until` (polled) turns true. It counts the bodies that returned.
struct BodyGate {
    std::mutex mutex;
    std::condition_variable cv;
    bool armed = false;
    bool released = false;
    std::function<bool()> until;
    std::atomic<int> returned{0};
    std::atomic<std::thread::id> thread{};

    BodyGate() = default;
    BodyGate(const BodyGate&) = delete;
    BodyGate& operator=(const BodyGate&) = delete;
    ~BodyGate() { release(); }

    void arm(std::function<bool()> release_when = nullptr) {
        std::lock_guard<std::mutex> lock(mutex);
        armed = true;
        released = false;
        until = std::move(release_when);
    }
    void release() {
        {
            std::lock_guard<std::mutex> lock(mutex);
            released = true;
        }
        cv.notify_all();
    }
    std::thread spawn(std::function<void()> body) {
        std::thread t([this, body = std::move(body)] {
            hold();
            body();
            ++returned;
        });
        thread = t.get_id();
        return t;
    }

private:
    void hold() {
        std::unique_lock<std::mutex> lock(mutex);
        if (!armed) return;
        const auto deadline = std::chrono::steady_clock::now() + 20s;
        while (!released && std::chrono::steady_clock::now() < deadline) {
            if (until) {
                lock.unlock();
                bool done = true;  // a getter that throws (the camera disconnected) ends the hold
                try {
                    done = until();
                } catch (...) {
                }
                lock.lock();
                if (done) break;
            }
            cv.wait_for(lock, 1ms);
        }
        armed = false;
    }
};

// A camera over the fake on a frozen task clock, its stream worker's thread id and a gate on its exposure bodies. The
// camera is last, so it is destroyed (its threads joined) before everything they touch.
struct Rig {
    alpacacore::test::CaseWatchdog watchdog{std::chrono::seconds(60)};
    alpacacore::test::FakeTaskClock clock;
    BodyGate gate;
    std::atomic<std::thread::id> worker{};
    alpacacore::test::Latch worker_hold;
    std::atomic<bool> hold_worker_once{false};
    FakeIGuiderV4L2 fake;
    alpacacore::test::LockedIGuiderV4L2 v4l2{fake};
    std::unique_ptr<alpacacore::CameraDriver> camera;

    Rig() {
        camera = ioptron::create_iguider_camera(0, "", v4l2, clock);
        ioptron::set_iguider_stream_spawn_for_testing(*camera, [this](std::function<void()> body) {
            std::thread t(std::move(body));
            worker = t.get_id();
            return t;
        });
        ioptron::set_iguider_exposure_spawn_for_testing(
            *camera, [this](std::function<void()> body) { return gate.spawn(std::move(body)); });
        // Holds the stream worker once, just woken inside a task-clock wait, with the driver mutex released.
        clock.set_after_wake([this](std::unique_lock<std::mutex>& lock, const std::function<bool()>&) {
            if (std::this_thread::get_id() != worker.load() || !hold_worker_once.exchange(false)) return;
            lock.unlock();
            worker_hold.block();
            lock.lock();
        });
    }
    ~Rig() {
        worker_hold.release();
        gate.release();
        camera.reset();
        clock.set_after_wake(nullptr);
    }

    void connect() {
        camera->set_connected(true);
        REQUIRE(fake.wait_for_frames(3, 2s));
    }
    // Starts a 1.2 s exposure (a new tick value, so the fourth frame after the write serves it at once) with its body
    // held, and waits until the worker has handed the frame and waits for the body to take it.
    void hand_a_frame_no_body_takes(std::function<bool()> release_when = nullptr) {
        gate.arm(std::move(release_when));
        camera->start_exposure(1.2, true);
        REQUIRE(clock.wait_for_waiter_thread(worker.load(), 3s));
    }
};

}  // namespace

// Falsified by: ioptron_iguider_camera_driver.cpp:855 change `session_.camera_state() == CameraState::Exposing` to
// `!=`, or `handed_` to false (the worker reads on and replaces the handed frame instead of waiting for the body).
TEST_CASE("iOptron iGuider Camera Driver - the stream worker holds a handed frame until the exposure body takes it",
          "[ioptron][iguider][camera][unit][taskclock]") {
    Rig rig;
    rig.connect();
    rig.hand_a_frame_no_body_takes();
    rig.gate.release();
    REQUIRE(wait_until([&] { return rig.camera->get_image_ready(); }, 5s));
    CHECK(rig.camera->get_image_array().data[0] == FakeIGuiderV4L2::exposure_marker(78));
}

// Falsified by: ioptron_iguider_camera_driver.cpp:626 delete the `driver.drop_handoff()` call in ~DropOnExit (the
// worker waits on for a frame the body already published).
TEST_CASE("iOptron iGuider Camera Driver - the stream worker reads on once the exposure body has published",
          "[ioptron][iguider][camera][unit][taskclock]") {
    Rig rig;
    rig.connect();
    rig.camera->start_exposure(1.2, true);
    REQUIRE(wait_until([&] { return rig.camera->get_image_ready(); }, 5s));
    const int frames = rig.fake.frames.load();
    CHECK(rig.fake.wait_for_frames(frames + 3, 3s));
}

// Falsified by: ioptron_iguider_camera_driver.cpp:421 delete the `drop_handoff()` call in abort_exposure() (the worker
// waits on for the frame the aborted body never took).
TEST_CASE("iOptron iGuider Camera Driver - an abort wakes the stream worker holding a frame no body took",
          "[ioptron][iguider][camera][unit][taskclock]") {
    Rig rig;
    rig.connect();
    auto& camera = *rig.camera;
    // The body runs only once the abort has taken the exposure from it, so it never takes the frame.
    rig.hand_a_frame_no_body_takes([&] { return camera.get_camera_state() != CameraState::Exposing; });
    camera.abort_exposure();
    CHECK(rig.gate.returned == 1);
    CHECK(camera.get_camera_state() == CameraState::Idle);
    const int frames = rig.fake.frames.load();
    CHECK(rig.fake.wait_for_frames(frames + 3, 3s));
}

// Falsified by: ioptron_iguider_camera_driver.cpp:740 delete the `drop_handoff()` call in stop_and_close() (the
// Disconnect joins a worker that still waits for the frame).
TEST_CASE("iOptron iGuider Camera Driver - a Disconnect wakes the stream worker holding a frame no body took",
          "[ioptron][iguider][camera][unit][taskclock]") {
    Rig rig;
    rig.connect();
    auto& camera = *rig.camera;
    // The body runs once the Disconnect has closed the session (its state left Exposing), so it never takes the frame.
    // That holds because CaptureSession::disconnect_and_join() sets the state to Idle and clears the owner under one
    // hold of the session mutex; if those writes split, the body could take the frame and pass on the mutant.
    rig.hand_a_frame_no_body_takes(
        [&] { return ioptron::iguider_session_state_for_testing(camera) != CameraState::Exposing; });
    std::atomic<bool> done{false};
    std::thread disconnect([&] {
        camera.set_connected(false);
        done = true;
    });
    CHECK(wait_until([&] { return done.load(); }, 3s));
    // A worker left waiting ends at its next task-clock timeout.
    alpacacore::test::join_or_abort(disconnect, [&] { return done.load(); }, rig.clock, 250ms);
    CHECK_FALSE(camera.get_connected());
    CHECK(rig.fake.open_handles() == 0);
}

// Falsified by: ioptron_iguider_camera_driver.cpp:899 delete the `session_.abort()` call in lose_link() (the body
// waits on to its watchdog after the camera is gone).
TEST_CASE("iOptron iGuider Camera Driver - an unplug ends the exposure body at once",
          "[ioptron][iguider][camera][unit][taskclock]") {
    Rig rig;
    rig.connect();
    auto& camera = *rig.camera;
    rig.fake.stalled = true;  // no frame serves the exposure: its body waits for one
    const int reads = rig.fake.stalled_reads.load();
    REQUIRE(wait_until([&] { return rig.fake.stalled_reads.load() > reads; }, 3s));
    camera.start_exposure(0.01, true);
    REQUIRE(rig.clock.wait_for_waiter_thread(rig.gate.thread.load(), 3s));

    rig.fake.unplugged = true;
    REQUIRE(wait_until([&] { return !camera.get_connected(); }, 3s));
    CHECK(wait_until([&] { return rig.gate.returned.load() == 1; }, 3s));
}

// Falsified by: ioptron_iguider_camera_driver.cpp:399 delete the `handed_.reset()` call in start_exposure() (the
// next body publishes the frame handed to the exposure that timed out).
TEST_CASE("iOptron iGuider Camera Driver - a new exposure never takes the frame handed to one that timed out",
          "[ioptron][iguider][camera][unit][taskclock]") {
    Rig rig;
    rig.connect();
    auto& camera = *rig.camera;
    rig.hand_a_frame_no_body_takes();
    rig.clock.advance(16s);  // past the watchdog: the worker stops waiting, the frame stays handed
    REQUIRE(camera.get_camera_state() == CameraState::Idle);
    rig.gate.release();  // the timed-out body never runs, so it never drops the frame
    REQUIRE(wait_until([&] { return rig.gate.returned.load() == 1; }, 3s));

    // No frame can serve the next exposure.
    const int frames = rig.fake.frames.load();
    REQUIRE(rig.fake.wait_for_frames(frames + 1, 3s));  // a frame after the step: the stall is not a fault
    rig.fake.stalled = true;
    const int reads = rig.fake.stalled_reads.load();
    REQUIRE(wait_until([&] { return rig.fake.stalled_reads.load() > reads; }, 3s));

    camera.start_exposure(0.01, true);
    CHECK(rig.clock.wait_for_waiter_thread(rig.gate.thread.load(), 3s));  // the body waits for a frame
    CHECK_FALSE(camera.get_image_ready());
    CHECK(camera.get_camera_state() == CameraState::Exposing);
    camera.abort_exposure();
}

// Falsified by: ioptron_iguider_camera_driver.cpp:855 change `handed_` to true (a worker that wakes into the next
// exposure keeps waiting, holding the driver mutex, instead of reading the frame it needs).
TEST_CASE("iOptron iGuider Camera Driver - a frame handed to a timed-out exposure does not hold the worker in the next",
          "[ioptron][iguider][camera][unit][taskclock]") {
    Rig rig;
    rig.connect();
    auto& camera = *rig.camera;
    rig.hand_a_frame_no_body_takes();
    rig.hold_worker_once = true;
    rig.clock.advance(16s);  // wakes the worker, held before it checks the frame again
    REQUIRE(rig.worker_hold.wait_entered());
    REQUIRE(camera.get_camera_state() == CameraState::Idle);  // the watchdog ended the exposure
    rig.gate.release();
    REQUIRE(wait_until([&] { return rig.gate.returned.load() == 1; }, 3s));

    camera.start_exposure(0.01, true);  // clears the handed frame: the worker wakes into this exposure
    const int frames = rig.fake.frames.load();
    rig.worker_hold.release();
    const bool reading = rig.fake.wait_for_frames(frames + 5, 3s);
    if (!reading) rig.clock.advance(60s);  // a worker spinning under the driver mutex stops at the watchdog
    REQUIRE(reading);
    REQUIRE(wait_until([&] { return camera.get_image_ready(); }, 5s));
    CHECK(camera.get_image_array().data[0] == FakeIGuiderV4L2::exposure_marker(1));
}

// Falsified by: ioptron_iguider_camera_driver.cpp:595 change `session_.wait_until_idle()` to false or true (the
// subframe write is refused while the body the watchdog ended is still returning).
TEST_CASE("iOptron iGuider Camera Driver - a subframe write waits for an exposure body the watchdog ended",
          "[ioptron][iguider][camera][unit][taskclock]") {
    Rig rig;
    rig.connect();
    auto& camera = *rig.camera;
    rig.clock.advance(1ms);  // the controls settled before the request, so a frame must also take the frame time
    rig.gate.arm();
    camera.start_exposure(0.01, true);  // no frame serves it: the clock is frozen short of that time
    rig.clock.advance(16s);
    REQUIRE(camera.get_camera_state() == CameraState::Idle);  // ended by the watchdog; its body has not returned

    int code = -2;
    std::atomic<std::thread::id> writer{};
    std::thread write([&] {
        writer = std::this_thread::get_id();
        code = alpacacore::test::worker_code_of([&] { camera.set_num_x(640); });
    });
    REQUIRE(wait_until([&] { return writer.load() != std::thread::id{}; }, 3s));
    const bool waited = rig.clock.wait_for_waiter_thread(writer.load(), 3s);
    rig.gate.release();
    write.join();
    CHECK(waited);
    CHECK(code == 0);
    CHECK(camera.get_num_x() == 640);
}
