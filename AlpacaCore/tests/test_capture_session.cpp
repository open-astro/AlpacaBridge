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

// Tests for util::CaptureSession (issue #1605). Every case runs on a
// FakeTaskClock and bounds each blocking step in real time, so a defect fails
// the case instead of hanging. "Blocked in the SDK" means a body waiting on a
// test-owned Gate that ignores the session's cancel; the Harness opens every
// gate before it destroys the session.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/camera_driver.h>
#include <alpacacore/util/capture_session.h>
#include <alpacacore/util/error_handling.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <new>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::AlpacaException;
using alpacacore::CameraState;
using alpacacore::ImageArray;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::worker_code_of;
using alpacacore::util::CaptureControl;
using alpacacore::util::CaptureReservation;
using alpacacore::util::CaptureSession;
using alpacacore::util::StopReason;
using namespace std::chrono_literals;

namespace {

constexpr auto kBound = 2s;
constexpr auto kMargin = 2s;  // the watchdog margin every case uses

using alpacacore::test::wait_until;

// A test-owned gate: a body blocked in wait() ignores the session's cancel.
class Gate {
public:
    void wait() {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this] { return open_; });
    }
    void open() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            open_ = true;
        }
        cv_.notify_all();
    }

private:
    std::mutex mutex_;
    std::condition_variable cv_;
    bool open_ = false;
};

// What a body saw, readable from the test thread.
struct Probe {
    std::atomic<bool> entered{false};
    std::atomic<bool> exited{false};
    std::atomic<int> wait_result{-1};  // -1 until the body's last wait returned
    std::atomic<StopReason> reason{StopReason::None};
    std::atomic<int> accepted{-1};  // -1 until the body offered its frame
};

using ProbePtr = std::shared_ptr<Probe>;
using GatePtr = std::shared_ptr<Gate>;

std::shared_ptr<const ImageArray> frame(std::int32_t first_pixel) {
    auto image = std::make_shared<ImageArray>();
    image->width = 2;
    image->height = 1;
    image->rank = 2;
    image->data = {first_pixel, 0};
    return image;
}

// Starts the SDK exposure, then polls the clock every 50 ms until stopped,
// and offers a frame at the end the way a late SDK return would.
CaptureSession::Body polling_body(const ProbePtr& p) {
    return [p](CaptureControl& c) {
        c.exposure_started();
        p->entered = true;
        bool more = true;
        while (more) {
            more = c.wait_for(50ms);
        }
        p->wait_result = 0;
        p->reason = c.stop_reason();
        p->accepted = c.image_ready(frame(7)) ? 1 : 0;
        p->exited = true;
    };
}

// Starts the SDK exposure, blocks in the SDK until the gate opens, then
// offers its frame.
CaptureSession::Body sdk_blocked_body(const ProbePtr& p, const GatePtr& g, std::int32_t pixel = 9) {
    return [p, g, pixel](CaptureControl& c) {
        c.exposure_started();
        p->entered = true;
        g->wait();
        p->reason = c.stop_reason();
        p->accepted = c.image_ready(frame(pixel)) ? 1 : 0;
        p->exited = true;
    };
}

// Waits on the clock until told to stop, then throws, the way the Player One
// download throws once POAStopExposure has run (fake_playerone_sdk.h,
// get_image_data).
CaptureSession::Body throws_when_stopped(const ProbePtr& p) {
    return [p](CaptureControl& c) {
        c.exposure_started();
        p->entered = true;
        while (c.wait_for(50ms)) {
        }
        p->reason = c.stop_reason();
        p->exited = true;
        throw std::runtime_error("late SDK failure after the stop");
    };
}

// Delivers a frame at once.
CaptureSession::Body instant_body(const ProbePtr& p, std::int32_t pixel) {
    return [p, pixel](CaptureControl& c) {
        c.exposure_started();
        p->entered = true;
        p->accepted = c.image_ready(frame(pixel)) ? 1 : 0;
        p->exited = true;
    };
}

// Waits 1 s on the clock once, then offers its frame.
CaptureSession::Body one_wait_body(const ProbePtr& p, std::int32_t pixel) {
    return [p, pixel](CaptureControl& c) {
        c.exposure_started();
        p->entered = true;
        p->wait_result = c.wait_for(1s) ? 1 : 0;
        p->reason = c.stop_reason();
        p->accepted = c.image_ready(frame(pixel)) ? 1 : 0;
        p->exited = true;
    };
}

// Captured by a body that arms it as its last step, it holds that body's
// thread after the body has returned, while the body's captures are dropped,
// until its gate opens. Unarmed (the body never ran) it holds nothing.
struct HoldOnDestroy {
    explicit HoldOnDestroy(GatePtr g) : gate(std::move(g)) {}
    HoldOnDestroy(const HoldOnDestroy&) = delete;
    HoldOnDestroy& operator=(const HoldOnDestroy&) = delete;
    ~HoldOnDestroy() {
        if (armed) {
            gate->wait();
        }
    }
    GatePtr gate;
    std::atomic<bool> armed{false};
};

// One fake clock and one session on it. The destructor opens every gate and
// only then destroys the session, so a failed case still tears down.
struct Harness {
    FakeTaskClock clock;
    std::unique_ptr<CaptureSession> session = std::make_unique<CaptureSession>("Test camera", clock, kMargin);
    std::vector<GatePtr> gates;

    GatePtr gate() {
        gates.push_back(std::make_shared<Gate>());
        return gates.back();
    }

    ~Harness() {
        for (auto& g : gates) {
            g->open();
        }
        session.reset();
    }

    // Runs `fn` on a helper thread and waits kBound of real time for it. If it
    // has not returned, advances the clock until it does so the case can
    // report, and returns false.
    bool returns_without_advance(const std::function<void()>& fn) {
        auto work = std::async(std::launch::async, fn);
        if (work.wait_for(kBound) == std::future_status::ready) {
            work.get();
            return true;
        }
        while (work.wait_for(1ms) != std::future_status::ready) {
            clock.advance(1s);
        }
        work.get();
        return false;
    }
};

}  // namespace

TEST_CASE("CaptureSession - start publishes Exposing and PercentCompleted follows the task clock",
          "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    h.session->start(10.0, polling_body(p));

    CHECK(h.session->camera_state() == CameraState::Exposing);
    CHECK(h.session->busy());
    CHECK_FALSE(h.session->image_ready());
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    CHECK(h.session->percent_completed() == Catch::Approx(0.0));

    h.clock.advance(5s);
    CHECK(h.session->percent_completed() == Catch::Approx(50.0));
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    h.clock.advance(5s);
    CHECK(h.session->percent_completed() == Catch::Approx(100.0));
    // 10 s + the 2 s margin: still exposing, never past 100 %.
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    h.clock.advance(1s);
    CHECK(h.session->camera_state() == CameraState::Exposing);
    CHECK(h.session->percent_completed() == Catch::Approx(100.0));
    h.session->abort();
}

TEST_CASE("CaptureSession - image_ready publishes the frame and commits the last exposure", "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    auto download = h.gate();

    CHECK(error_code_of([&] { (void)h.session->last_exposure_duration(); }) == AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { (void)h.session->last_exposure_start_time(); }) == AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { (void)h.session->image(); }) == AlpacaError::InvalidOperation);
    try {
        (void)h.session->image();
        FAIL("Expected AlpacaException");
    } catch (const AlpacaException& e) {
        CHECK(e.is_asked_too_early());
    }

    const auto before = std::chrono::system_clock::now();
    h.session->start(10.0, [p, sdk, download](CaptureControl& c) {
        c.exposure_started();
        p->entered = true;
        sdk->wait();
        c.reading_out();
        download->wait();
        p->accepted = c.image_ready(frame(42)) ? 1 : 0;
        p->exited = true;
    });
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    CHECK(error_code_of([&] { (void)h.session->image(); }) == AlpacaError::InvalidOperation);

    sdk->open();
    CHECK(wait_until([&] { return h.session->camera_state() == CameraState::Download; }));
    CHECK(h.session->busy());
    CHECK_FALSE(h.session->image_ready());

    download->open();
    REQUIRE(wait_until([&] { return p->exited.load(); }));
    CHECK(p->accepted == 1);
    CHECK(h.session->image_ready());
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK(wait_until([&] { return !h.session->busy(); }));
    REQUIRE(h.session->image() != nullptr);
    CHECK(h.session->image()->data.front() == 42);
    CHECK(h.session->last_exposure_duration() == Catch::Approx(10.0));
    CHECK(h.session->last_exposure_start_time() >= before);
    CHECK(h.session->last_exposure_start_time() <= std::chrono::system_clock::now());
    CHECK_FALSE(h.session->failure().has_value());
}

TEST_CASE("CaptureSession - abort wakes the body, discards the frame and keeps the last good exposure",
          "[util][capture-session]") {
    Harness h;
    auto first = std::make_shared<Probe>();
    h.session->start(0.5, instant_body(first, 5));
    REQUIRE(wait_until([&] { return h.session->image_ready(); }));
    const auto first_start = h.session->last_exposure_start_time();

    auto p = std::make_shared<Probe>();
    h.session->start(10.0, polling_body(p));
    CHECK_FALSE(h.session->image_ready());  // a new start drops the previous frame
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    REQUIRE(h.clock.wait_for_waiters(1, kBound));

    // No advance: abort must wake the body's clock wait.
    CHECK(h.returns_without_advance([&] { h.session->abort(); }));
    CHECK(p->exited);
    CHECK(p->reason == StopReason::Cancelled);
    CHECK(p->accepted == 0);  // the aborted body's frame is dropped
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK_FALSE(h.session->busy());
    CHECK_FALSE(h.session->image_ready());
    CHECK(error_code_of([&] { (void)h.session->image(); }) == AlpacaError::InvalidOperation);
    CHECK_FALSE(h.session->failure().has_value());
    CHECK(h.session->last_exposure_duration() == Catch::Approx(0.5));
    CHECK(h.session->last_exposure_start_time() == first_start);

    h.session->abort();  // idle: a no-op
    CHECK(h.session->camera_state() == CameraState::Idle);
}

// #1745: a body that fails after the driver began stopping the SDK exposure does not fail the exposure.
TEST_CASE("CaptureSession - a throw after set_stopping is dropped, and set_stopping(false) hands ownership back",
          "[util][capture-session]") {
    for (const bool hand_back : {false, true}) {
        Harness h;
        std::promise<void> release;
        std::shared_future<void> gate = release.get_future().share();
        h.session->start(1.0, [gate](CaptureControl&) {
            gate.wait();
            throw std::runtime_error("download broken by the stop");
        });
        h.session->set_stopping(true);
        if (hand_back) h.session->set_stopping(false);
        release.set_value();
        REQUIRE(wait_until([&] { return !h.session->busy(); }));
        if (hand_back) {
            CHECK(*h.session->failure() == "download broken by the stop");
        } else {
            CHECK_FALSE(h.session->failure().has_value());
            CHECK(h.session->camera_state() == CameraState::Exposing);
            h.session->abort();
            CHECK(h.session->camera_state() == CameraState::Idle);
            CHECK(error_code_of([&] { (void)h.session->image_ready(); }) == 0);
        }
    }
}

TEST_CASE("CaptureSession - a body that throws fails the exposure until the next start", "[util][capture-session]") {
    Harness h;
    h.session->start(1.0, [](CaptureControl& c) {
        c.exposure_started();
        throw std::runtime_error("scripted SDK failure");
    });
    REQUIRE(wait_until([&] { return h.session->failure().has_value(); }));
    CHECK(*h.session->failure() == "scripted SDK failure");
    CHECK(wait_until([&] { return !h.session->busy(); }));
    // ASCOM: the completion property raises the failure; the camera is ready
    // for the next exposure (open choice 1 in the plan).
    CHECK(h.session->camera_state() == CameraState::Idle);
    std::string message;
    CHECK(error_code_of([&] { (void)h.session->image_ready(); }, &message) == AlpacaError::DriverException);
    CHECK(message.find("scripted SDK failure") != std::string::npos);
    CHECK(error_code_of([&] { (void)h.session->image(); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { (void)h.session->last_exposure_duration(); }) == AlpacaError::InvalidOperation);

    h.session->abort();  // not exposing: the failure stays
    CHECK(error_code_of([&] { (void)h.session->image_ready(); }) == AlpacaError::DriverException);

    auto p = std::make_shared<Probe>();
    h.session->start(1.0, polling_body(p));
    CHECK_FALSE(h.session->failure().has_value());
    CHECK(error_code_of([&] { (void)h.session->image_ready(); }) == 0);
    CHECK(h.session->camera_state() == CameraState::Exposing);
    h.session->abort();
}

TEST_CASE("CaptureSession - the watchdog fails an exposure stuck in the SDK and ignores its late frame",
          "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(1.0, sdk_blocked_body(p, sdk));
    REQUIRE(wait_until([&] { return p->entered.load(); }));

    h.clock.advance(2999ms);  // 1 s exposure + 2 s margin, less 1 ms
    CHECK(h.session->camera_state() == CameraState::Exposing);
    CHECK_FALSE(h.session->failure().has_value());
    h.clock.advance(1ms);
    CHECK(h.session->camera_state() == CameraState::Idle);
    REQUIRE(h.session->failure().has_value());
    CHECK(error_code_of([&] { (void)h.session->image_ready(); }) == AlpacaError::DriverException);
    CHECK(h.session->busy());  // the body is still in the SDK

    sdk->open();
    REQUIRE(wait_until([&] { return p->exited.load(); }));
    CHECK(p->accepted == 0);  // the late frame is not published
    CHECK(error_code_of([&] { (void)h.session->image_ready(); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { (void)h.session->image(); }) == AlpacaError::DriverException);
    CHECK(wait_until([&] { return !h.session->busy(); }));
    CHECK(error_code_of([&] { (void)h.session->last_exposure_duration(); }) == AlpacaError::InvalidOperation);
}

TEST_CASE("CaptureSession - the watchdog ends a body that waits on the clock", "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    h.session->start(1.0, [p](CaptureControl& c) {
        c.exposure_started();
        p->entered = true;
        p->wait_result = c.wait_for(10s) ? 1 : 0;  // longer than the deadline
        p->reason = c.stop_reason();
        p->exited = true;
    });
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    REQUIRE(h.clock.wait_for_waiters(1, kBound));

    h.clock.advance(3s);  // the deadline; no getter is read first
    REQUIRE(wait_until([&] { return p->exited.load(); }));
    CHECK(p->wait_result == 0);
    CHECK(p->reason == StopReason::Cancelled);
    CHECK(h.session->failure().has_value());
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK(error_code_of([&] { (void)h.session->image_ready(); }) == AlpacaError::DriverException);
}

// Decision 0020 rule 4, issue #1973: the ToupTek body waits for the SDK frame event with no poll step. Falsified by:
// capture_session.h start() without its signalled_ = false (the first wait returns at once), or abort() without its
// cv_.notify_all() before the join (the waiting body sleeps to the deadline and the abort joins it there).
TEST_CASE("CaptureSession - wait_for_signal returns at the signal, keeps an early one and an abort wakes it",
          "[util][capture-session]") {
    Harness h;
    h.session->signal();  // the previous exposure's event: start() clears it
    auto p = std::make_shared<Probe>();
    h.session->start(1.0, [p](CaptureControl& c) {
        p->entered = true;
        p->wait_result = c.wait_for_signal() ? 1 : 0;
        p->accepted = c.image_ready(frame(1)) ? 1 : 0;
        p->exited = true;
    });
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    CHECK_FALSE(p->exited.load());
    h.session->signal();
    REQUIRE(wait_until([&] { return p->exited.load(); }));
    CHECK(p->wait_result == 1);
    CHECK(p->accepted == 1);

    // An event that lands before the body waits is kept.
    auto early = std::make_shared<Probe>();
    h.session->start(1.0, [early, session = h.session.get()](CaptureControl& c) {
        session->signal();
        early->wait_result = c.wait_for_signal() ? 1 : 0;
        early->accepted = c.image_ready(frame(2)) ? 1 : 0;
        early->exited = true;
    });
    REQUIRE(wait_until([&] { return early->exited.load(); }));
    CHECK(early->wait_result == 1);
    CHECK(early->accepted == 1);

    // No event: an abort wakes the wait at once, with no clock advance.
    auto aborted = std::make_shared<Probe>();
    h.session->start(1.0, [aborted](CaptureControl& c) {
        aborted->entered = true;
        aborted->wait_result = c.wait_for_signal() ? 1 : 0;
        aborted->exited = true;
    });
    REQUIRE(wait_until([&] { return aborted->entered.load(); }));
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    auto abort = std::async(std::launch::async, [&] { h.session->abort(); });
    const bool prompt = abort.wait_for(kBound) == std::future_status::ready;
    if (!prompt) h.clock.advance(3s);  // the deadline frees a regressed join so the case fails, not hangs
    abort.get();
    CHECK(prompt);
    CHECK(aborted->wait_result == 0);
    CHECK(h.session->camera_state() == CameraState::Idle);
}

// Falsified by: capture_session.h wait_for_signal() waiting an hour instead of to the deadline (the body of an event
// that never comes stays in the wait, and the exposure's thread with it).
TEST_CASE("CaptureSession - wait_for_signal gives up at the deadline when no signal comes", "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    h.session->start(1.0, [p](CaptureControl& c) {
        p->entered = true;
        p->wait_result = c.wait_for_signal() ? 1 : 0;
        p->exited = true;
    });
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    h.clock.advance(1s + kMargin);  // no getter runs, so the waiting body itself finds the deadline
    REQUIRE(wait_until([&] { return p->exited.load(); }));
    CHECK(p->wait_result == 0);
    CHECK(error_code_of([&] { (void)h.session->image_ready(); }) == AlpacaError::DriverException);
}

TEST_CASE("CaptureSession - start while exposing is refused and leaves the exposure running",
          "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    h.session->start(10.0, polling_body(p));
    REQUIRE(wait_until([&] { return p->entered.load(); }));

    auto second = std::make_shared<Probe>();
    CHECK(error_code_of([&] { h.session->start(1.0, instant_body(second, 1)); }) == AlpacaError::InvalidOperation);
    CHECK_FALSE(second->entered);
    CHECK(h.session->camera_state() == CameraState::Exposing);
    CHECK_FALSE(p->exited);
    h.session->abort();
    CHECK(p->reason == StopReason::Cancelled);
}

TEST_CASE("CaptureSession - start waits for a body still in the SDK and starts once it returns",
          "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(1.0, sdk_blocked_body(p, sdk));
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    h.clock.advance(3s);  // the watchdog fails it; the body stays in the SDK
    REQUIRE(h.session->failure().has_value());

    auto next = std::make_shared<Probe>();
    auto work = std::async(std::launch::async, [&] { h.session->start(1.0, instant_body(next, 3)); });
    REQUIRE(h.clock.wait_for_waiters(1, kBound));  // start's bounded wait
    CHECK_FALSE(next->entered);                    // never two bodies on one camera
    sdk->open();                                   // the old body returns
    REQUIRE(work.wait_for(kBound) == std::future_status::ready);
    work.get();
    REQUIRE(wait_until([&] { return h.session->image_ready(); }));
    CHECK(h.session->image()->data.front() == 3);
    CHECK(p->accepted == 0);
}

TEST_CASE("CaptureSession - start refuses after kStartTimeout when the old body stays in the SDK",
          "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(1.0, sdk_blocked_body(p, sdk));
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    h.clock.advance(3s);
    REQUIRE(h.session->failure().has_value());
    const auto failure = *h.session->failure();

    auto next = std::make_shared<Probe>();
    auto work = std::async(std::launch::async, [&] { h.session->start(1.0, instant_body(next, 3)); });
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    h.clock.advance(CaptureSession::kStartTimeout);
    REQUIRE(work.wait_for(kBound) == std::future_status::ready);
    CHECK(error_code_of([&] { work.get(); }) == AlpacaError::InvalidOperation);
    // A refused start changes nothing.
    CHECK_FALSE(next->entered);
    REQUIRE(h.session->failure().has_value());
    CHECK(*h.session->failure() == failure);
    CHECK(h.session->busy());

    sdk->open();
    REQUIRE(wait_until([&] { return !h.session->busy(); }));
    CHECK(error_code_of([&] { h.session->start(1.0, instant_body(next, 4)); }) == 0);
    CHECK(wait_until([&] { return h.session->image_ready(); }));
}

// Falsified by: capture_session.h cancel() joining the body (it blocks until the SDK returns), or not taking ownership
// away (the state stays Exposing, or the late frame is published) (#2721).
TEST_CASE("CaptureSession - cancel returns while the body is still in the SDK and drops its frame",
          "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(10.0, sdk_blocked_body(p, sdk));
    REQUIRE(wait_until([&] { return p->entered.load(); }));

    CHECK(h.returns_without_advance([&] { h.session->cancel(); }));
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK(h.session->busy());  // the body has not returned
    CHECK_FALSE(p->exited);

    sdk->open();
    REQUIRE(wait_until([&] { return !h.session->busy(); }));
    CHECK(p->reason == StopReason::Cancelled);
    CHECK(p->accepted == 0);
    CHECK_FALSE(h.session->image_ready());
    CHECK_FALSE(h.session->failure().has_value());

    h.session->cancel();  // idle: a no-op
    CHECK(h.session->camera_state() == CameraState::Idle);
}

// CI run 48664545411 (#3524): cancel() takes the exposure from the body under the session mutex and marks the slot
// cancelled only after it unlocks. A body that checked its stop reason in that gap read None, so a driver treated an
// error raised by its own stop (a GPhoto shutter release) as a failure. The stop reason follows the ownership; a body
// that published its frame is not stopped by that.
TEST_CASE("CaptureSession - a body reads Cancelled once cancel takes its exposure, before the slot is told",
          "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->set_cancel_gap_for_testing([p, sdk] {
        sdk->open();
        (void)wait_until([&] { return p->exited.load(); });
    });
    h.session->start(10.0, sdk_blocked_body(p, sdk));
    REQUIRE(wait_until([&] { return p->entered.load(); }));

    h.session->cancel();  // returns once the body has ended inside the gap
    CHECK(p->exited);
    CHECK(p->reason == StopReason::Cancelled);
    CHECK(p->accepted == 0);

    REQUIRE(wait_until([&] { return !h.session->busy(); }));
    auto published = std::make_shared<Probe>();
    h.session->start(1.0, [published](CaptureControl& c) {
        published->accepted = c.image_ready(frame(5)) ? 1 : 0;
        published->reason = c.stop_reason();
        published->exited = true;
    });
    REQUIRE(wait_until([&] { return published->exited.load(); }));
    CHECK(published->accepted == 1);
    CHECK(published->reason == StopReason::None);
}

// Falsified by: capture_session.h start_locked() refusing after its wait on running_ > 0 alone (the new exposure
// starts under the cancel, which then cancels it), or settings_locked_locked() losing its `pending_ > 0`.
TEST_CASE("CaptureSession - start refuses after kStartTimeout when a cancel is still running after its body ended",
          "[util][capture-session]") {
    alpacacore::test::Latch gap;
    std::atomic<bool> returned{false};
    Harness h;
    h.session->set_cancel_gap_for_testing([&] { gap.block(); });
    h.session->set_spawn_for_testing([&returned](std::function<void()> body) {
        return std::thread([&returned, body = std::move(body)] {
            body();
            returned = true;
        });
    });
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(10.0, sdk_blocked_body(p, sdk));
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    auto cancel = std::async(std::launch::async, [&] { h.session->cancel(); });
    const alpacacore::test::ReleaseLatchOnExit release{gap};
    REQUIRE(gap.wait_entered());
    sdk->open();
    REQUIRE(wait_until([&] { return returned.load(); }));  // only the cancel keeps the session busy now
    CHECK(h.session->settings_locked());                   // and it still holds the settings

    auto next = std::make_shared<Probe>();
    auto work = std::async(std::launch::async, [&] { h.session->start(1.0, instant_body(next, 3)); });
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    h.clock.advance(CaptureSession::kStartTimeout);
    REQUIRE(work.wait_for(kBound) == std::future_status::ready);
    CHECK(error_code_of([&] { work.get(); }) == AlpacaError::InvalidOperation);
    CHECK_FALSE(next->entered);

    gap.release();
    cancel.get();
    CHECK_FALSE(h.session->busy());
    CHECK(error_code_of([&] { h.session->start(1.0, instant_body(next, 4)); }) == 0);
    CHECK(wait_until([&] { return h.session->image_ready(); }));
}

// Falsified by: capture_session.h start() waiting the kStartTimeout constant instead of the bound the session was
// built with (#2831).
TEST_CASE("CaptureSession - a session built with its own start bound waits that long before refusing",
          "[util][capture-session]") {
    Harness h;
    h.session = std::make_unique<CaptureSession>("Test camera", h.clock, kMargin, 5000ms);
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(10.0, sdk_blocked_body(p, sdk));
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    h.session->cancel();

    auto next = std::make_shared<Probe>();
    auto work = std::async(std::launch::async, [&] { h.session->start(1.0, instant_body(next, 3)); });
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    h.clock.advance(CaptureSession::kStartTimeout);
    CHECK(work.wait_for(200ms) == std::future_status::timeout);  // the default bound has passed, its own has not
    h.clock.advance(3000ms);
    REQUIRE(work.wait_for(kBound) == std::future_status::ready);
    CHECK(error_code_of([&] { work.get(); }) == AlpacaError::InvalidOperation);
    CHECK_FALSE(next->entered);
}

// Falsified by: capture_session.h wait_until_idle() returning before a cancelled body returns, or not waking when it
// does (#2831).
TEST_CASE("CaptureSession - wait_until_idle waits for a cancelled body and returns true when it ends",
          "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(10.0, sdk_blocked_body(p, sdk));
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    h.session->cancel();

    auto work = std::async(std::launch::async, [&] { return h.session->wait_until_idle(); });
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    CHECK(work.wait_for(200ms) == std::future_status::timeout);
    sdk->open();
    REQUIRE(work.wait_for(kBound) == std::future_status::ready);
    CHECK(work.get());
    CHECK_FALSE(h.session->busy());
}

// Falsified by: capture_session.h wait_until_idle() waiting past the session's start bound, or reporting idle while
// the body is still in the SDK (#2831).
TEST_CASE("CaptureSession - wait_until_idle gives up after the start bound", "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(10.0, sdk_blocked_body(p, sdk));
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    h.session->cancel();

    auto work = std::async(std::launch::async, [&] { return h.session->wait_until_idle(); });
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    h.clock.advance(CaptureSession::kStartTimeout);
    REQUIRE(work.wait_for(kBound) == std::future_status::ready);
    CHECK_FALSE(work.get());
    CHECK(h.session->busy());
}

// Falsified by: capture_session.h wait_until_idle() waiting while an exposure runs (a geometry write must be refused
// at once then), or not ending early on a close (#2831).
TEST_CASE("CaptureSession - wait_until_idle returns at once while exposing and early on a disconnect",
          "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(10.0, sdk_blocked_body(p, sdk));
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    bool idle = true;
    CHECK(h.returns_without_advance([&] { idle = h.session->wait_until_idle(); }));
    CHECK_FALSE(idle);

    h.session->cancel();
    auto work = std::async(std::launch::async, [&] { return h.session->wait_until_idle(); });
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    auto closing = std::async(std::launch::async, [&] { h.session->disconnect_and_join(); });
    REQUIRE(work.wait_for(kBound) == std::future_status::ready);  // the close wakes it, no clock advance
    CHECK_FALSE(work.get());
    sdk->open();
    REQUIRE(closing.wait_for(kBound) == std::future_status::ready);
    closing.get();
}

// Falsified by: capture_session.h cancel() leaving running_ at 0 for a body still in the SDK (start() runs a second
// body beside it) (#2721).
TEST_CASE("CaptureSession - start waits for a cancelled body and starts once it returns", "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(10.0, sdk_blocked_body(p, sdk));
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    h.session->cancel();

    auto next = std::make_shared<Probe>();
    auto work = std::async(std::launch::async, [&] { h.session->start(1.0, instant_body(next, 3)); });
    REQUIRE(h.clock.wait_for_waiters(1, kBound));  // start's bounded wait
    CHECK_FALSE(next->entered);                    // never two bodies on one camera
    sdk->open();
    REQUIRE(work.wait_for(kBound) == std::future_status::ready);
    work.get();
    REQUIRE(wait_until([&] { return h.session->image_ready(); }));
    CHECK(h.session->image()->data.front() == 3);
}

TEST_CASE("CaptureSession - two starts over a body still in the SDK start one body and getters never wait",
          "[util][capture-session]") {
    Harness h;
    auto stale = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(1.0, sdk_blocked_body(stale, sdk));
    REQUIRE(wait_until([&] { return stale->entered.load(); }));
    h.clock.advance(3s);  // the watchdog fails it; the body stays in the SDK
    REQUIRE(h.session->failure().has_value());

    auto a = std::make_shared<Probe>();
    auto b = std::make_shared<Probe>();
    auto start_a =
        std::async(std::launch::async, [&] { return error_code_of([&] { h.session->start(10.0, polling_body(a)); }); });
    auto start_b =
        std::async(std::launch::async, [&] { return error_code_of([&] { h.session->start(10.0, polling_body(b)); }); });
    const auto ready = [](std::future<int>& f) { return f.wait_for(0s) == std::future_status::ready; };
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    // Both wait on the clock, or one was refused at once: either way the
    // session is settled before the getters are read.
    REQUIRE(wait_until([&] { return h.clock.waiter_count() >= 2 || ready(start_a) || ready(start_b); }));

    // Getters while start() waits: none waits for it (decision 0016 rule 1),
    // and a start that has not started changes nothing.
    CameraState state = CameraState::Exposing;
    int ready_error = -1;
    bool busy = false;
    CHECK(h.returns_without_advance([&] {
        state = h.session->camera_state();
        ready_error = error_code_of([&] { (void)h.session->image_ready(); });
        busy = h.session->busy();
        (void)h.session->percent_completed();
        (void)h.session->failure();
    }));
    CHECK(state == CameraState::Idle);
    CHECK(ready_error == AlpacaError::DriverException);
    CHECK(busy);
    CHECK_FALSE(a->entered);
    CHECK_FALSE(b->entered);

    sdk->open();  // the stale body returns
    REQUIRE(start_a.wait_for(kBound) == std::future_status::ready);
    REQUIRE(start_b.wait_for(kBound) == std::future_status::ready);
    const int result_a = start_a.get();
    const int result_b = start_b.get();
    // Exactly one start succeeds; the other sees it exposing and is refused.
    CHECK(((result_a == 0 && result_b == AlpacaError::InvalidOperation) ||
           (result_b == 0 && result_a == AlpacaError::InvalidOperation)));
    CHECK(wait_until([&] { return a->entered.load() || b->entered.load(); }));
    CHECK(a->entered.load() != b->entered.load());  // never two bodies on one camera
    CHECK(stale->accepted == 0);
    CHECK(h.session->camera_state() == CameraState::Exposing);
    h.session->abort();
}

TEST_CASE("CaptureSession - disconnect_and_join cancels the body and clears the session", "[util][capture-session]") {
    Harness h;
    auto first = std::make_shared<Probe>();
    h.session->start(0.5, instant_body(first, 5));
    REQUIRE(wait_until([&] { return h.session->image_ready(); }));

    auto p = std::make_shared<Probe>();
    h.session->start(10.0, polling_body(p));
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    REQUIRE(h.clock.wait_for_waiters(1, kBound));

    CHECK(h.returns_without_advance([&] { h.session->disconnect_and_join(); }));
    CHECK(p->exited);
    CHECK(p->reason == StopReason::Cancelled);
    CHECK(p->accepted == 0);
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK_FALSE(h.session->busy());
    CHECK_FALSE(h.session->image_ready());
    CHECK(error_code_of([&] { (void)h.session->image(); }) == AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { (void)h.session->last_exposure_duration(); }) == AlpacaError::InvalidOperation);

    SECTION("a kept failure is cleared too") {
        h.session->open();  // the next connect
        h.session->start(1.0, [](CaptureControl&) { throw std::runtime_error("scripted SDK failure"); });
        REQUIRE(wait_until([&] { return h.session->failure().has_value(); }));
        h.session->disconnect_and_join();
        CHECK_FALSE(h.session->failure().has_value());
        CHECK(error_code_of([&] { (void)h.session->image_ready(); }) == 0);
    }
}

TEST_CASE("CaptureSession - discard_image drops a ready frame and keeps the last exposure", "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    h.session->start(0.5, instant_body(p, 5));
    REQUIRE(wait_until([&] { return h.session->image_ready(); }));
    REQUIRE(wait_until([&] { return !h.session->busy(); }));

    h.session->discard_image();
    CHECK_FALSE(h.session->image_ready());
    CHECK(error_code_of([&] { (void)h.session->image(); }) == AlpacaError::InvalidOperation);
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK(h.session->last_exposure_duration() == Catch::Approx(0.5));
}

TEST_CASE("CaptureSession - fail ends the exposure with the driver's failure and cancels the body",
          "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    h.session->start(10.0, polling_body(p));
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    REQUIRE(h.clock.wait_for_waiters(1, kBound));

    h.session->fail("scripted stop failure");
    REQUIRE(wait_until([&] { return p->exited.load(); }));  // no advance: the body is woken
    CHECK(p->reason == StopReason::Cancelled);
    CHECK(p->accepted == 0);
    CHECK(h.session->camera_state() == CameraState::Idle);
    REQUIRE(h.session->failure().has_value());
    CHECK(*h.session->failure() == "scripted stop failure");
    CHECK(error_code_of([&] { (void)h.session->image_ready(); }) == AlpacaError::DriverException);

    h.session->fail("a later failure");  // not exposing: a no-op
    CHECK(*h.session->failure() == "scripted stop failure");
}

TEST_CASE("CaptureSession - a start during an abort's join waits for it and its body is not cancelled",
          "[util][capture-session]") {
    Harness h;
    auto a = std::make_shared<Probe>();
    auto held = h.gate();
    auto hold = std::make_shared<HoldOnDestroy>(held);
    h.session->start(10.0, [a, hold](CaptureControl& c) {
        c.exposure_started();
        a->entered = true;
        while (c.wait_for(50ms)) {
        }
        a->reason = c.stop_reason();
        hold->armed = true;
        a->exited = true;
    });
    hold.reset();  // the body holds the only reference
    REQUIRE(wait_until([&] { return a->entered.load(); }));
    REQUIRE(h.clock.wait_for_waiters(1, kBound));

    auto aborting = std::async(std::launch::async, [&] { h.session->abort(); });
    // The cancel wakes the body and it returns; its thread then waits while
    // its captures are dropped, so abort's join has not returned.
    REQUIRE(wait_until([&] { return a->exited.load(); }));
    CHECK(a->reason == StopReason::Cancelled);
    CHECK(aborting.wait_for(0s) == std::future_status::timeout);

    auto b = std::make_shared<Probe>();
    auto starting = std::async(std::launch::async,
                               [&] { return error_code_of([&] { h.session->start(10.0, one_wait_body(b, 11)); }); });
    // An abort counts as pending until its join returns: the start waits on
    // the clock instead of starting a body that join could still cancel.
    CHECK(h.clock.wait_for_waiters(1, kBound));
    CHECK_FALSE(b->entered);
    CHECK(h.session->camera_state() == CameraState::Idle);

    held->open();
    REQUIRE(aborting.wait_for(kBound) == std::future_status::ready);
    aborting.get();
    REQUIRE(starting.wait_for(kBound) == std::future_status::ready);
    CHECK(starting.get() == 0);
    REQUIRE(wait_until([&] { return b->entered.load(); }));
    CHECK(h.session->camera_state() == CameraState::Exposing);
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    h.clock.advance(1s);
    REQUIRE(wait_until([&] { return b->exited.load(); }));
    CHECK(b->wait_result == 1);
    CHECK(b->reason == StopReason::None);  // the earlier abort never reached it
    CHECK(b->accepted == 1);
    CHECK(h.session->image_ready());
    CHECK(h.session->image()->data.front() == 11);
}

TEST_CASE("CaptureSession - disconnect_and_join closes the session: start raises NotConnected until open",
          "[util][capture-session]") {
    Harness h;
    auto first = std::make_shared<Probe>();
    h.session->start(0.5, instant_body(first, 5));
    REQUIRE(wait_until([&] { return h.session->image_ready(); }));
    REQUIRE(wait_until([&] { return !h.session->busy(); }));
    h.session->disconnect_and_join();

    auto late = std::make_shared<Probe>();
    std::string message;
    CHECK(error_code_of([&] { h.session->start(1.0, instant_body(late, 6)); }, &message) == AlpacaError::NotConnected);
    CHECK_FALSE(message.empty());
    // A refused start publishes nothing and runs no body.
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK_FALSE(h.session->busy());
    CHECK_FALSE(h.session->image_ready());
    CHECK_FALSE(late->entered);
    h.session->abort();                // closed and idle: a no-op
    h.session->disconnect_and_join();  // already closed: stays closed
    CHECK(error_code_of([&] { h.session->start(1.0, instant_body(late, 6)); }) == AlpacaError::NotConnected);
    CHECK_FALSE(late->entered);

    h.session->open();
    h.session->open();  // already open: a no-op
    CHECK(error_code_of([&] { h.session->start(1.0, instant_body(late, 6)); }) == 0);
    REQUIRE(wait_until([&] { return late->exited.load(); }));
    CHECK(late->accepted == 1);
    CHECK(h.session->image_ready());
    CHECK(h.session->image()->data.front() == 6);
}

TEST_CASE("CaptureSession - disconnect_and_join during an abort's join returns only once that body has returned",
          "[util][capture-session]") {
    Harness h;
    auto a = std::make_shared<Probe>();
    auto after_stop = h.gate();  // the SDK call the body makes after the stop
    h.session->start(10.0, [a, after_stop](CaptureControl& c) {
        c.exposure_started();
        a->entered = true;
        while (c.wait_for(50ms)) {
        }
        a->reason = c.stop_reason();
        a->wait_result = 0;
        after_stop->wait();
        a->exited = true;
    });
    REQUIRE(wait_until([&] { return a->entered.load(); }));
    REQUIRE(h.clock.wait_for_waiters(1, kBound));

    auto aborting = std::async(std::launch::async, [&] { h.session->abort(); });
    REQUIRE(wait_until([&] { return a->wait_result.load() == 0; }));  // abort's join now waits for it
    auto disconnecting = std::async(std::launch::async, [&] { h.session->disconnect_and_join(); });
    // A disconnect that saw the slot already emptied by abort() must still
    // wait for that join: the driver closes the camera when it returns
    // (docs/failures/0011).
    CHECK(disconnecting.wait_for(100ms) == std::future_status::timeout);
    CHECK_FALSE(a->exited);

    after_stop->open();
    REQUIRE(aborting.wait_for(kBound) == std::future_status::ready);
    aborting.get();
    REQUIRE(disconnecting.wait_for(kBound) == std::future_status::ready);
    disconnecting.get();
    CHECK(a->exited);
    CHECK(a->reason == StopReason::Cancelled);
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK_FALSE(h.session->busy());
    CHECK(error_code_of([&] { h.session->start(1.0, instant_body(a, 1)); }) == AlpacaError::NotConnected);
}

TEST_CASE("CaptureSession - a start waiting when disconnect_and_join begins is refused and never runs after the clear",
          "[util][capture-session]") {
    Harness h;
    auto stale = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(1.0, sdk_blocked_body(stale, sdk));
    REQUIRE(wait_until([&] { return stale->entered.load(); }));
    h.clock.advance(3s);  // the watchdog fails it; the body stays in the SDK
    REQUIRE(h.session->failure().has_value());

    auto next = std::make_shared<Probe>();
    auto starting = std::async(std::launch::async,
                               [&] { return error_code_of([&] { h.session->start(10.0, polling_body(next)); }); });
    REQUIRE(h.clock.wait_for_waiters(1, kBound));  // start's bounded wait
    auto disconnecting = std::async(std::launch::async, [&] { h.session->disconnect_and_join(); });
    // The close ends that wait at once, while the old body is still in the
    // SDK and the disconnect still joins it.
    CHECK(starting.wait_for(kBound) == std::future_status::ready);
    CHECK(disconnecting.wait_for(0s) == std::future_status::timeout);
    // No reopen while that disconnect still joins: its clear would wipe the
    // new connection's exposure.
    CHECK(error_code_of([&] { h.session->open(); }) == AlpacaError::InvalidOperation);

    sdk->open();  // the old body returns; the join ends
    REQUIRE(disconnecting.wait_for(kBound) == std::future_status::ready);
    disconnecting.get();
    REQUIRE(starting.wait_for(kBound) == std::future_status::ready);
    CHECK(starting.get() == AlpacaError::NotConnected);
    CHECK_FALSE(next->entered);  // no body after the clear: the driver closes the camera next
    CHECK(stale->accepted == 0);
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK_FALSE(h.session->busy());
    CHECK_FALSE(h.session->failure().has_value());
    CHECK(error_code_of([&] { h.session->start(1.0, instant_body(next, 2)); }) == AlpacaError::NotConnected);
}

TEST_CASE("CaptureSession - a stale body's late throw is never kept", "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();

    SECTION("after abort") {
        h.session->start(10.0, throws_when_stopped(p));
        REQUIRE(wait_until([&] { return p->entered.load(); }));
        REQUIRE(h.clock.wait_for_waiters(1, kBound));
        h.session->abort();  // joins: the throw has happened when it returns
        CHECK(p->exited);
        CHECK(p->reason == StopReason::Cancelled);
        CHECK_FALSE(h.session->failure().has_value());
        CHECK(error_code_of([&] { CHECK_FALSE(h.session->image_ready()); }) == 0);
        CHECK(h.session->camera_state() == CameraState::Idle);
    }

    SECTION("after fail") {
        h.session->start(10.0, throws_when_stopped(p));
        REQUIRE(wait_until([&] { return p->entered.load(); }));
        REQUIRE(h.clock.wait_for_waiters(1, kBound));
        h.session->fail("scripted stop failure");
        REQUIRE(wait_until([&] { return p->exited.load() && !h.session->busy(); }));
        REQUIRE(h.session->failure().has_value());
        CHECK(*h.session->failure() == "scripted stop failure");
        std::string message;
        CHECK(error_code_of([&] { (void)h.session->image_ready(); }, &message) == AlpacaError::DriverException);
        CHECK(message.find("late SDK failure") == std::string::npos);
    }

    SECTION("after the watchdog") {
        auto sdk = h.gate();
        h.session->start(1.0, [p, sdk](CaptureControl& c) {
            c.exposure_started();
            p->entered = true;
            sdk->wait();
            p->exited = true;
            throw std::runtime_error("late SDK failure after the stop");
        });
        REQUIRE(wait_until([&] { return p->entered.load(); }));
        h.clock.advance(3s);  // 1 s exposure + 2 s margin
        REQUIRE(h.session->failure().has_value());
        const auto deadline_failure = *h.session->failure();
        CHECK(deadline_failure.find("late SDK failure") == std::string::npos);

        sdk->open();
        REQUIRE(wait_until([&] { return p->exited.load() && !h.session->busy(); }));
        REQUIRE(h.session->failure().has_value());
        CHECK(*h.session->failure() == deadline_failure);
    }

    SECTION("after disconnect_and_join") {
        h.session->start(10.0, throws_when_stopped(p));
        REQUIRE(wait_until([&] { return p->entered.load(); }));
        REQUIRE(h.clock.wait_for_waiters(1, kBound));
        h.session->disconnect_and_join();
        CHECK(p->exited);
        CHECK(p->reason == StopReason::Cancelled);
        CHECK_FALSE(h.session->failure().has_value());
        CHECK(error_code_of([&] { CHECK_FALSE(h.session->image_ready()); }) == 0);
    }
}

// Tagged [stress-guard]: the sanitizers-tsan job runs it under ThreadSanitizer.
TEST_CASE("CaptureSession - destruction joins a body blocked in the SDK once it returns",
          "[util][capture-session][stress-guard]") {
    FakeTaskClock clock;
    auto session = std::make_unique<CaptureSession>("Test camera", clock, kMargin);
    auto p = std::make_shared<Probe>();
    auto sdk = std::make_shared<Gate>();
    session->start(1.0, sdk_blocked_body(p, sdk));
    REQUIRE(wait_until([&] { return p->entered.load(); }));

    auto work = std::async(std::launch::async, [&] { session.reset(); });
    CHECK(work.wait_for(100ms) == std::future_status::timeout);  // it joins, never detaches
    sdk->open();
    REQUIRE(work.wait_for(kBound) == std::future_status::ready);
    work.get();
    CHECK(p->exited);
}

// Tagged [stress-guard]: the sanitizers-tsan job runs it under ThreadSanitizer,
// which reports a data race, or a lock-order inversion between `driver` (a
// test mutex standing in for the driver's mutex_), the session mutex and the
// slot mutex. Getters, fail(), discard_image() and open() run under
// `driver`, and so does a body's publish, as the driver calls them; start(),
// abort() and disconnect_and_join() run without it (decision 0006 rule 4).
// disconnect_and_join() runs on its own thread, racing abort()'s join: when
// it returns, no body may still be inside (docs/failures/0011).
TEST_CASE("CaptureSession - lock-order storm: getters under the driver mutex race every session call",
          "[util][capture-session][stress-guard]") {
    struct Shared {
        std::mutex driver;
        std::atomic<bool> done{false};
        std::atomic<int> starts{0};
        std::atomic<int> bodies{0};
        std::atomic<int> inside{0};  // bodies that have entered and not returned
        std::atomic<int> inside_after_disconnect{0};
        std::atomic<long> seen{0};
        std::atomic<bool> reserving{false};  // the start thread waits for the driver mutex to reserve
    };
    struct Inside {
        explicit Inside(std::atomic<int>& n) : count(n) { ++count; }
        Inside(const Inside&) = delete;
        Inside& operator=(const Inside&) = delete;
        ~Inside() { --count; }
        std::atomic<int>& count;
    };
    Shared s;  // declared before the Harness, so it outlives every body
    Harness h;

    const auto body = [&s](int kind) -> CaptureSession::Body {
        return [&s, kind](CaptureControl& c) {
            const Inside inside(s.inside);
            c.exposure_started();
            ++s.bodies;
            if (kind == 0) {  // until abort, fail or the watchdog
                while (c.wait_for(20ms)) {
                }
                // The SDK call after the stop takes a while, so joins overlap.
                for (int i = 0; i < 200; ++i) {
                    std::this_thread::yield();
                }
                return;
            }
            (void)c.wait_for(20ms);
            if (kind == 1) {
                throw std::runtime_error("scripted storm failure");
            }
            std::lock_guard<std::mutex> lock(s.driver);
            c.reading_out();
            (void)c.image_ready(frame(kind));
        };
    };

    const auto wait_for_first_body = [&s] {
        while (!s.done && s.bodies == 0) {
            std::this_thread::yield();
        }
    };

    auto storm = std::async(std::launch::async, [&] {
        std::vector<std::thread> threads;
        for (int i = 0; i < 2; ++i) {
            threads.emplace_back([&] {
                // Every result feeds `seen`, so no read is optimised away.
                while (!s.done) {
                    if (s.reserving) {
                        std::this_thread::yield();
                        continue;
                    }
                    {
                        std::lock_guard<std::mutex> lock(s.driver);
                        int seen = static_cast<int>(h.session->camera_state());
                        seen += h.session->busy() ? 1 : 0;
                        seen += worker_code_of([&] { seen += h.session->image_ready() ? 1 : 0; });
                        seen += worker_code_of([&] {
                            const auto image = h.session->image();
                            seen += image ? image->data.front() : 0;
                        });
                        seen += static_cast<int>(h.session->percent_completed());
                        seen += h.session->failure().has_value() ? 1 : 0;
                        seen += worker_code_of([&] { seen += static_cast<int>(h.session->last_exposure_duration()); });
                        seen += h.session->settings_locked() ? 1 : 0;  // rule 9: under the driver mutex
                        seen += h.session->starting() ? 1 : 0;
                        s.seen += seen;
                    }
                    // std::mutex is not fair: two readers that re-take the driver mutex the moment they drop it
                    // starve the start thread's reserve() under it (past the 30 s bound on the CI build, #2337), so
                    // they step aside while it waits for the mutex.
                    std::this_thread::yield();
                }
            });
        }
        threads.emplace_back([&] {
            // On a loaded host every abort could else beat every body.
            wait_for_first_body();
            for (int i = 0; !s.done; ++i) {
                if (i % 3 == 0) {
                    h.session->abort();
                } else if (i % 3 == 1) {
                    std::lock_guard<std::mutex> lock(s.driver);
                    (void)h.session->record_abort();
                } else {
                    std::lock_guard<std::mutex> lock(s.driver);
                    h.session->fail("scripted storm stop failure");
                    h.session->discard_image();
                }
                std::this_thread::yield();
            }
        });
        threads.emplace_back([&] {  // a disconnect, then the next connect, every few bodies
            int last = 0;
            while (!s.done) {
                if (s.bodies < last + 3) {
                    std::this_thread::yield();
                    continue;
                }
                last = s.bodies;
                h.session->disconnect_and_join();
                if (s.inside != 0) {
                    ++s.inside_after_disconnect;
                }
                std::lock_guard<std::mutex> lock(s.driver);
                h.session->open();
            }
        });
        threads.emplace_back([&] {  // moves the watchdog and start()'s bounded wait
            // Time moved before the first body gets in lets the watchdog end its exposure: the body then never runs.
            wait_for_first_body();
            while (!s.done) {
                h.clock.advance(50ms);
                std::this_thread::yield();
            }
        });
        for (int i = 0; i < 20000 && s.bodies < 300; ++i) {
            const int code = error_code_of([&] {
                if (i % 2 == 0) {
                    h.session->start(0.05, body(i % 3));
                    return;
                }
                // Rule 9: reserve under the driver mutex, start without it.
                CaptureReservation reservation;
                {
                    s.reserving = true;
                    std::lock_guard<std::mutex> lock(s.driver);
                    s.reserving = false;
                    reservation = h.session->reserve();
                }
                (void)h.session->start(std::move(reservation), 0.05, body(i % 3));
            });
            if (code == 0) {
                ++s.starts;
                // The bounded loop does not run out on refused starts before the first body gets in. No abort and no
                // clock step comes before that body, so nothing ends its exposure and the wait ends.
                wait_for_first_body();
            }
        }
        s.done = true;
        for (auto& t : threads) {
            t.join();
        }
    });
    if (storm.wait_for(30s) != std::future_status::ready) {
        // A deadlock: its threads still use the session, so the case cannot
        // unwind; end the binary instead of hanging it.
        std::fputs("CaptureSession lock-order storm deadlocked\n", stderr);
        std::abort();
    }
    storm.get();
    CHECK(s.starts > 0);
    CHECK(s.bodies > 0);
    CHECK(s.inside_after_disconnect == 0);

    h.session->disconnect_and_join();
    CHECK_FALSE(h.session->busy());
    h.session->open();
    auto p = std::make_shared<Probe>();
    h.session->start(10.0, polling_body(p));
    CHECK(h.session->camera_state() == CameraState::Exposing);
    h.session->abort();
}

namespace {
using Spawn = std::function<std::thread(std::function<void()>)>;
Spawn plain_spawn() {
    return [](std::function<void()> f) { return std::thread(std::move(f)); };
}
// Holds the slot thread on `g` before it runs `f`.
Spawn held_spawn(const GatePtr& g) {
    return [g](std::function<void()> f) {
        return std::thread([g, f = std::move(f)]() mutable {
            g->wait();
            f();
        });
    };
}
}  // namespace

TEST_CASE("CaptureSession - a start reserved before a close or an abort never runs its body",
          "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto held = h.gate();
    h.session->set_spawn_for_testing(held_spawn(held));
    h.session->start(10.0, polling_body(p));  // reserved; its thread waits before run_body

    SECTION("disconnect_and_join") {
        auto closing = std::async(std::launch::async, [&] { h.session->disconnect_and_join(); });
        REQUIRE(wait_until([&] {
            return error_code_of([&] { h.session->start(1.0, polling_body(p)); }) == AlpacaError::NotConnected;
        }));
        held->open();
        REQUIRE(closing.wait_for(kBound) == std::future_status::ready);
        closing.get();
    }
    SECTION("abort") {
        auto aborting = std::async(std::launch::async, [&] { h.session->abort(); });
        REQUIRE(wait_until([&] { return h.session->camera_state() == CameraState::Idle; }));
        held->open();
        REQUIRE(aborting.wait_for(kBound) == std::future_status::ready);
        aborting.get();
    }
    CHECK_FALSE(p->entered);
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK_FALSE(h.session->busy());
    CHECK_FALSE(h.session->failure().has_value());
}

TEST_CASE("CaptureSession - a refused body thread rolls the start back and the next start runs",
          "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    h.session->start(1.0, instant_body(p, 5));
    REQUIRE(wait_until([&] { return h.session->image_ready(); }));
    auto earlier = h.session->image();
    REQUIRE(wait_until([&] { return !h.session->busy(); }));

    SECTION("a refused thread") {
        h.session->set_spawn_for_testing([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
        CHECK(error_code_of([&] { h.session->start(1.0, polling_body(p)); }) == AlpacaError::DriverException);
    }
    SECTION("bad_alloc") {
        // The slot reports an allocation failure as DriverException, like EAGAIN (#2084).
        h.session->set_spawn_for_testing([](std::function<void()>) -> std::thread { throw std::bad_alloc(); });
        CHECK(error_code_of([&] { h.session->start(1.0, polling_body(p)); }) == AlpacaError::DriverException);
    }
    CHECK_FALSE(h.session->busy());
    CHECK(h.session->image_ready());  // the earlier frame, not Exposing
    CHECK(h.session->image() == earlier);
    CHECK(h.session->camera_state() == CameraState::Idle);

    h.session->set_spawn_for_testing(plain_spawn());
    auto q = std::make_shared<Probe>();
    h.session->start(1.0, instant_body(q, 6));
    REQUIRE(wait_until([&] { return q->exited.load(); }));
}

TEST_CASE("CaptureSession - a refused body thread keeps the earlier failure", "[util][capture-session]") {
    Harness h;
    h.session->start(10.0, [](CaptureControl&) { throw std::runtime_error("earlier failure"); });
    REQUIRE(wait_until([&] { return h.session->failure().has_value() && !h.session->busy(); }));
    h.session->set_spawn_for_testing([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK(error_code_of([&] { h.session->start(1.0, [](CaptureControl&) {}); }) == AlpacaError::DriverException);
    REQUIRE(h.session->failure().has_value());
    CHECK(*h.session->failure() == "earlier failure");
    CHECK_FALSE(h.session->busy());
}

TEST_CASE("CaptureSession - a stale body's reading_out does not move the session", "[util][capture-session]") {
    Harness h;
    auto sdk = h.gate();
    auto p = std::make_shared<Probe>();
    auto body = [p, sdk](CaptureControl& c) {
        c.exposure_started();
        p->entered = true;
        sdk->wait();
        c.reading_out();
        p->exited = true;
    };

    SECTION("after fail") {
        h.session->start(10.0, body);
        REQUIRE(wait_until([&] { return p->entered.load(); }));
        h.session->fail("x");
        sdk->open();
        REQUIRE(wait_until([&] { return p->exited.load() && !h.session->busy(); }));
        REQUIRE(h.session->failure().has_value());
        CHECK(*h.session->failure() == "x");
    }
    SECTION("after abort") {
        h.session->start(10.0, body);
        REQUIRE(wait_until([&] { return p->entered.load(); }));
        auto aborting = std::async(std::launch::async, [&] { h.session->abort(); });
        REQUIRE(wait_until([&] { return h.session->camera_state() == CameraState::Idle; }));
        sdk->open();
        REQUIRE(aborting.wait_for(kBound) == std::future_status::ready);
        aborting.get();
        CHECK_FALSE(h.session->failure().has_value());
    }
    CHECK(h.session->camera_state() == CameraState::Idle);
}

TEST_CASE("CaptureSession - a refused body thread does not restore state over a close", "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    h.session->start(1.0, instant_body(p, 5));
    REQUIRE(wait_until([&] { return h.session->image_ready() && !h.session->busy(); }));

    std::future<void> closing;
    h.session->set_spawn_for_testing([&](std::function<void()>) -> std::thread {
        closing = std::async(std::launch::async, [&] { h.session->disconnect_and_join(); });
        REQUIRE(wait_until([&] {
            return error_code_of([&] { h.session->start(1.0, [](CaptureControl&) {}); }) == AlpacaError::NotConnected;
        }));
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK(error_code_of([&] { h.session->start(1.0, polling_body(p)); }) == AlpacaError::DriverException);
    REQUIRE(closing.wait_for(kBound) == std::future_status::ready);
    closing.get();
    CHECK_FALSE(h.session->image_ready());  // the closed session stays cleared
    CHECK_FALSE(h.session->busy());
}

// Falsified by: capture_session.h start() using margin_ instead of watchdog_margin for the deadline (#1979).
TEST_CASE("CaptureSession - a per-start margin sets the watchdog deadline", "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(1.0, sdk_blocked_body(p, sdk), 10s);
    REQUIRE(wait_until([&] { return p->entered.load(); }));

    h.clock.advance(10999ms);  // 1 s exposure + 10 s margin, less 1 ms; the constructor margin would end it at 3 s
    CHECK(h.session->camera_state() == CameraState::Exposing);
    CHECK_FALSE(h.session->failure().has_value());
    h.clock.advance(1ms);
    CHECK(h.session->camera_state() == CameraState::Idle);
    REQUIRE(h.session->failure().has_value());
    CHECK(h.session->failure()->find("did not complete before its deadline") != std::string::npos);
}

// Falsified by: capture_session.h start() defaulting watchdog_margin to something other than margin_ (#1979).
TEST_CASE("CaptureSession - a start without a margin keeps the constructor margin", "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(1.0, sdk_blocked_body(p, sdk));
    REQUIRE(wait_until([&] { return p->entered.load(); }));

    h.clock.advance(2999ms);  // 1 s exposure + kMargin, less 1 ms
    CHECK(h.session->camera_state() == CameraState::Exposing);
    CHECK_FALSE(h.session->failure().has_value());
    h.clock.advance(1ms);
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK(h.session->failure().has_value());
}

// Falsified by: capture_session.h drop `const` from margin_ and have start() store watchdog_margin into it (#1979).
TEST_CASE("CaptureSession - a per-start margin does not carry over to the next start", "[util][capture-session]") {
    Harness h;
    auto first = std::make_shared<Probe>();
    h.session->start(1.0, polling_body(first), 10s);
    REQUIRE(wait_until([&] { return first->entered.load(); }));
    h.session->abort();
    REQUIRE(wait_until([&] { return !h.session->busy(); }));

    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(1.0, sdk_blocked_body(p, sdk));
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    h.clock.advance(2999ms);
    CHECK(h.session->camera_state() == CameraState::Exposing);
    h.clock.advance(1ms);  // 3 s, not 11 s
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK(h.session->failure().has_value());
}

// Falsified by: capture_session.h drop `const` from margin_ and have start() write watchdog_margin into it before
// require_startable_locked() (#1979): the next start without a margin then gets 61 s, not 3 s.
TEST_CASE("CaptureSession - a refused start leaves the margin alone", "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(1.0, sdk_blocked_body(p, sdk));
    REQUIRE(wait_until([&] { return p->entered.load(); }));

    auto second = std::make_shared<Probe>();
    CHECK(error_code_of([&] { h.session->start(1.0, instant_body(second, 1), 60s); }) == AlpacaError::InvalidOperation);
    CHECK_FALSE(second->entered);
    h.clock.advance(2999ms);
    CHECK(h.session->camera_state() == CameraState::Exposing);
    h.clock.advance(1ms);  // still the running exposure's 3 s deadline
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK(h.session->failure().has_value());
    sdk->open();
    REQUIRE(wait_until([&] { return !h.session->busy(); }));

    // The refused start's 60 s did not stick: the next start without a margin ends at 3 s.
    auto third = std::make_shared<Probe>();
    auto sdk3 = h.gate();
    h.session->start(1.0, sdk_blocked_body(third, sdk3));
    REQUIRE(wait_until([&] { return third->entered.load(); }));
    h.clock.advance(2999ms);
    CHECK(h.session->camera_state() == CameraState::Exposing);
    h.clock.advance(1ms);
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK(h.session->failure().has_value());
}

// Falsified by: capture_session.h start() taking the larger of watchdog_margin and margin_ (#1979).
TEST_CASE("CaptureSession - a shorter per-start margin ends the exposure earlier", "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(1.0, sdk_blocked_body(p, sdk), 500ms);
    REQUIRE(wait_until([&] { return p->entered.load(); }));

    h.clock.advance(1499ms);
    CHECK(h.session->camera_state() == CameraState::Exposing);
    CHECK_FALSE(h.session->failure().has_value());
    h.clock.advance(1ms);
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK(h.session->failure().has_value());
}

// #2043: a driver that stops the SDK exposure marks the exposure in flight as stopping and records its token in
// one session hold (begin_stop()), and the body compares the token with its own. The token names the exposure in
// flight and nothing else: 0 while idle, the running body's own token while it exposes, 0 again once it has
// published or been aborted, and a new start mints a new one. A body that returns without a frame after it was
// marked has its failure dropped, as after set_stopping(true). A token minted before the session start, or a
// stopping mark set apart from the token read (the ZWO driver's old scheme), left a body refusing its trigger
// and the session keeping "the exposure ended without an image".
TEST_CASE("CaptureSession - begin_stop marks the body that owns the exposure, returns its token and 0 otherwise",
          "[util][capture-session]") {
    Harness h;
    CHECK(h.session->begin_stop() == 0);

    std::atomic<std::uint64_t> seen{0};
    auto p = std::make_shared<Probe>();
    h.session->start(10.0, [p, &seen](CaptureControl& c) {
        c.exposure_started();
        seen = c.token();
        p->entered = true;
        bool more = true;
        while (more) {
            more = c.wait_for(50ms);
        }
        p->exited = true;
    });
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    const std::uint64_t first = h.session->begin_stop();
    CHECK(first != 0);
    CHECK(first == seen.load());
    CHECK(h.session->camera_state() == CameraState::Exposing);  // marked, not ended: abort() ends it
    h.session->abort();
    REQUIRE(wait_until([&] { return p->exited.load(); }));
    CHECK(h.session->begin_stop() == 0);
    CHECK_NOTHROW(h.session->image_ready());  // no failure kept

    // A body that returns without a frame after the mark: dropped, not kept (the stopping mark came with it).
    auto q = std::make_shared<Probe>();
    auto gate = h.gate();
    h.session->start(10.0, [q, gate](CaptureControl& c) {
        c.exposure_started();
        q->entered = true;
        gate->wait();  // the driver marks the stop while the body is in the SDK
        q->exited = true;
    });
    REQUIRE(wait_until([&] { return q->entered.load(); }));
    const std::uint64_t second = h.session->begin_stop();
    CHECK(second != 0);
    CHECK(second != first);
    gate->open();
    REQUIRE(wait_until([&] { return q->exited.load(); }));
    // The mark alone ends nothing: the driver's abort() (or disconnect_and_join()) does, as after set_stopping(true).
    CHECK(h.session->camera_state() == CameraState::Exposing);
    h.session->abort();
    REQUIRE(wait_until([&] { return !h.session->busy(); }));
    CHECK_NOTHROW(h.session->image_ready());  // dropped: no "ended without an image"
    CHECK(h.session->camera_state() == CameraState::Idle);

    // A refused start mints nothing; the next accepted one is a new token, never an old one.
    auto r = std::make_shared<Probe>();
    h.session->start(1.0, instant_body(r, 7));
    REQUIRE(wait_until([&] { return r->exited.load(); }));
    CHECK(h.session->image_ready());
    CHECK(h.session->begin_stop() == 0);  // Ready, not exposing
    auto u = std::make_shared<Probe>();
    h.session->start(10.0, polling_body(u));
    REQUIRE(wait_until([&] { return u->entered.load(); }));
    require_alpaca_error([&] { h.session->start(1.0, instant_body(std::make_shared<Probe>(), 8)); },
                         AlpacaError::InvalidOperation);
    const std::uint64_t fourth = h.session->begin_stop();
    CHECK(fourth != 0);
    CHECK(fourth != second);
    h.session->abort();
}

// Decision 0020 rule 9 (issue #2260): the session owns the start reservation the four adopters rebuilt by hand.

TEST_CASE("CaptureSession - a reservation locks the settings until it is dropped", "[util][capture-session][reserve]") {
    Harness h;
    CHECK_FALSE(h.session->settings_locked());
    CHECK_FALSE(h.session->starting());
    {
        CaptureReservation reservation = h.session->reserve();
        CHECK(static_cast<bool>(reservation));
        CHECK(h.session->settings_locked());
        CHECK(h.session->starting());
        CHECK(error_code_of([&] { h.session->ensure_settings_unlocked(); }) == AlpacaError::InvalidOperation);
    }
    CHECK_FALSE(h.session->settings_locked());
    CHECK_FALSE(h.session->starting());
    CHECK(error_code_of([&] { h.session->ensure_settings_unlocked(); }) == 0);
}

TEST_CASE("CaptureSession - a second reserve is refused while one is held, and while exposing",
          "[util][capture-session][reserve]") {
    Harness h;
    CaptureReservation first = h.session->reserve();
    CHECK(error_code_of([&] { (void)h.session->reserve(); }) == AlpacaError::InvalidOperation);
    // An unreserved start is refused too while a start holds the reservation.
    auto other = std::make_shared<Probe>();
    CHECK(error_code_of([&] { h.session->start(1.0, instant_body(other, 1)); }) == AlpacaError::InvalidOperation);
    CHECK_FALSE(other->entered);

    auto p = std::make_shared<Probe>();
    CHECK_FALSE(h.session->start(std::move(first), 10.0, polling_body(p)));
    CHECK_FALSE(static_cast<bool>(first));  // consumed
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    CHECK_FALSE(h.session->starting());
    CHECK(h.session->settings_locked());  // Exposing
    CHECK(error_code_of([&] { (void)h.session->reserve(); }) == AlpacaError::InvalidOperation);
    h.session->abort();
    CHECK_FALSE(h.session->settings_locked());
}

TEST_CASE("CaptureSession - reserve on a closed session is NotConnected", "[util][capture-session][reserve]") {
    Harness h;
    h.session->disconnect_and_join();
    CHECK(error_code_of([&] { (void)h.session->reserve(); }) == AlpacaError::NotConnected);
    h.session->open();
    CHECK(error_code_of([&] { (void)h.session->reserve(); }) == 0);
}

TEST_CASE("CaptureSession - a start with the reservation publishes Exposing and consumes it",
          "[util][capture-session][reserve]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    CaptureReservation reservation = h.session->reserve();
    CHECK_FALSE(h.session->start(std::move(reservation), 1.0, instant_body(p, 5)));
    REQUIRE(wait_until([&] { return h.session->image_ready(); }));
    CHECK(h.session->image()->data.front() == 5);
    CHECK_FALSE(h.session->starting());
    CHECK_FALSE(h.session->settings_locked());  // a ready frame unlocks the settings
    // The next reservation is free at once.
    CHECK(error_code_of([&] { (void)h.session->reserve(); }) == 0);
}

// Issue #2627: a body that published its frame may still be returning (its last log line, the slot's unwind) when
// the client reads the frame, the driver drops it (ToupTek's idle AbortExposure) and the client writes a setting. That
// write must not be refused as "during an exposure", because nothing is exposing and nothing failed.
TEST_CASE("CaptureSession - a dropped frame does not lock the settings while its body is still returning",
          "[util][capture-session][reserve]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto returning = h.gate();
    h.session->start(1.0, [p, returning](CaptureControl& c) {
        c.exposure_started();
        p->accepted = c.image_ready(frame(4)) ? 1 : 0;
        returning->wait();  // published, not yet returned
    });
    REQUIRE(wait_until([&] { return h.session->image_ready(); }));
    REQUIRE(h.session->busy());
    CHECK_FALSE(h.session->settings_locked());
    h.session->discard_image();  // ToupTek's idle AbortExposure
    CHECK_FALSE(h.session->settings_locked());
    CHECK(error_code_of([&] { h.session->ensure_settings_unlocked(); }) == 0);  // the write after it
    returning->open();
    REQUIRE(wait_until([&] { return !h.session->busy(); }));
    CHECK_FALSE(h.session->settings_locked());
}

TEST_CASE("CaptureSession - a refused start releases the reservation", "[util][capture-session][reserve]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(1.0, sdk_blocked_body(p, sdk));
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    h.clock.advance(3s);  // the watchdog fails it; the body stays in the SDK
    REQUIRE(h.session->failure().has_value());

    CaptureReservation reservation = h.session->reserve();  // a body only returning does not refuse reserve()
    auto next = std::make_shared<Probe>();
    int code = 0;
    auto work = std::async(std::launch::async, [&] {
        code = error_code_of([&] { (void)h.session->start(std::move(reservation), 1.0, instant_body(next, 3)); });
    });
    REQUIRE(h.clock.wait_for_waiters(1, kBound));  // start()'s bounded wait
    CHECK(h.session->starting());
    h.clock.advance(CaptureSession::kStartTimeout);
    REQUIRE(work.wait_for(kBound) == std::future_status::ready);
    work.get();
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK_FALSE(next->entered);
    CHECK_FALSE(h.session->starting());
    sdk->open();
    REQUIRE(wait_until([&] { return !h.session->busy(); }));
    CHECK_FALSE(h.session->settings_locked());
}

TEST_CASE("CaptureSession - an abort during the reservation ends the start as it publishes, and no body runs",
          "[util][capture-session][reserve]") {
    Harness h;
    CHECK_FALSE(h.session->record_abort());  // nothing reserved: nothing recorded
    CaptureReservation reservation = h.session->reserve();
    CHECK(h.session->record_abort());
    h.session->abort();  // abort() leaves the reservation held: an abort is not a disconnect
    CHECK(h.session->starting());
    auto p = std::make_shared<Probe>();
    CHECK(h.session->start(std::move(reservation), 10.0, instant_body(p, 6)));
    // Applied in the same step that would publish Exposing: Idle at once, no frame, and the body never ran.
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK_FALSE(h.session->image_ready());
    CHECK_FALSE(h.session->starting());
    CHECK_FALSE(h.session->busy());
    CHECK_FALSE(p->entered);
    // The next start runs normally.
    auto next = std::make_shared<Probe>();
    CaptureReservation again = h.session->reserve();
    CHECK_FALSE(h.session->start(std::move(again), 1.0, instant_body(next, 7)));
    REQUIRE(wait_until([&] { return h.session->image_ready(); }));
    CHECK(h.session->image()->data.front() == 7);
}

TEST_CASE("CaptureSession - an abort recorded for a refused start does not reach the next exposure",
          "[util][capture-session][reserve]") {
    Harness h;
    // The next reserved start must report no abort and deliver its frame.
    const auto next_start_is_clean = [&](std::int32_t pixel) {
        auto p = std::make_shared<Probe>();
        CaptureReservation reservation = h.session->reserve();
        CHECK_FALSE(h.session->start(std::move(reservation), 1.0, instant_body(p, pixel)));
        REQUIRE(wait_until([&] { return h.session->image_ready(); }));
        CHECK(h.session->image()->data.front() == pixel);
    };
    SECTION("a start a disconnect refused") {
        CaptureReservation reservation = h.session->reserve();
        CHECK(h.session->record_abort());
        h.session->disconnect_and_join();
        h.session->open();
        auto p = std::make_shared<Probe>();
        CHECK(error_code_of([&] { (void)h.session->start(std::move(reservation), 1.0, instant_body(p, 1)); }) ==
              AlpacaError::NotConnected);
        CHECK_FALSE(p->entered);
        next_start_is_clean(4);
    }
    SECTION("a reservation released without a start") {
        {
            CaptureReservation dropped = h.session->reserve();
            CHECK(h.session->record_abort());
        }
        next_start_is_clean(5);
    }
}

TEST_CASE("CaptureSession - disconnect_and_join drops a held reservation and its start is NotConnected",
          "[util][capture-session][reserve]") {
    Harness h;
    CaptureReservation reservation = h.session->reserve();
    h.session->disconnect_and_join();
    CHECK_FALSE(h.session->starting());
    CHECK_FALSE(h.session->settings_locked());
    auto p = std::make_shared<Probe>();
    CHECK(error_code_of([&] { (void)h.session->start(std::move(reservation), 1.0, instant_body(p, 2)); }) ==
          AlpacaError::NotConnected);
    CHECK_FALSE(p->entered);
    // Reopened, the dropped reservation still never starts: only a new one does.
    h.session->open();
    CHECK(error_code_of([&] { (void)h.session->reserve(); }) == 0);
}

TEST_CASE("CaptureSession - a disconnect while a reserved start waits refuses it with NotConnected",
          "[util][capture-session][reserve]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(1.0, sdk_blocked_body(p, sdk));
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    h.clock.advance(3s);
    REQUIRE(h.session->failure().has_value());

    CaptureReservation reservation = h.session->reserve();
    auto next = std::make_shared<Probe>();
    int code = 0;
    auto work = std::async(std::launch::async, [&] {
        code = error_code_of([&] { (void)h.session->start(std::move(reservation), 1.0, instant_body(next, 3)); });
    });
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    auto disconnect = std::async(std::launch::async, [&] { h.session->disconnect_and_join(); });
    REQUIRE(work.wait_for(kBound) == std::future_status::ready);
    work.get();
    CHECK(code == AlpacaError::NotConnected);
    CHECK_FALSE(next->entered);
    sdk->open();  // the old body returns, so the disconnect's join ends
    REQUIRE(disconnect.wait_for(kBound) == std::future_status::ready);
    disconnect.get();
}

TEST_CASE("CaptureSession - a failed body still returning keeps the settings locked until it returns",
          "[util][capture-session][reserve]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    auto sdk = h.gate();
    h.session->start(1.0, sdk_blocked_body(p, sdk));
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    h.clock.advance(3s);  // the watchdog fails it; the body stays in the SDK
    REQUIRE(h.session->failure().has_value());
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK(h.session->settings_locked());
    sdk->open();
    REQUIRE(wait_until([&] { return !h.session->busy(); }));
    CHECK_FALSE(h.session->settings_locked());
}

// An exposure past its watchdog deadline is not in progress: reserve() applies the watchdog first, as start() and the
// state getters do, so a StartExposure right after a deadline passes is not refused as "already in progress".
TEST_CASE("CaptureSession - reserve applies the watchdog to an exposure past its deadline",
          "[util][capture-session][reserve]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    h.session->start(1.0, polling_body(p));
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    h.clock.advance(4s);  // past 1 s + the 2 s margin; no getter has run since
    CaptureReservation reservation;
    CHECK(error_code_of([&] { reservation = h.session->reserve(); }) == 0);
    CHECK(static_cast<bool>(reservation));
    CHECK(h.session->failure().has_value());
}

// Issue #1736: a body that learns its download length only after the exposure (QHY's slow readout modes) moves the
// watchdog deadline later, never earlier, and only while it owns the session.

TEST_CASE("CaptureSession - extend_deadline moves the watchdog deadline later", "[util][capture-session][extend]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    std::atomic<int> extended{-1};
    h.session->start(1.0, [&, p](CaptureControl& c) {
        c.exposure_started();
        extended = c.extend_deadline(10s) ? 1 : 0;
        p->entered = true;
        while (c.wait_for(50ms)) {
        }
        p->exited = true;
    });
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    CHECK(extended == 1);
    // 1 s + the 2 s margin would have failed it by 3 s; the extension holds it to 10 s from the call.
    for (int i = 0; i < 18; ++i) {
        REQUIRE(h.clock.wait_for_waiters(1, kBound));
        h.clock.advance(500ms);
    }
    CHECK(h.session->camera_state() == CameraState::Exposing);
    CHECK_FALSE(h.session->failure().has_value());
    h.clock.advance(2s);  // past the extended deadline
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK(h.session->failure().has_value());
}

TEST_CASE("CaptureSession - extend_deadline never shortens the deadline", "[util][capture-session][extend]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    h.session->start(10.0, [p](CaptureControl& c) {
        c.exposure_started();
        (void)c.extend_deadline(1s);
        p->entered = true;
        while (c.wait_for(50ms)) {
        }
        p->exited = true;
    });
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    h.clock.advance(5s);  // past the 1 s asked for, inside 10 s + the margin
    CHECK(h.session->camera_state() == CameraState::Exposing);
    CHECK_FALSE(h.session->failure().has_value());
    h.session->abort();
}

TEST_CASE("CaptureSession - a body that no longer owns the session cannot extend the deadline",
          "[util][capture-session][extend]") {
    Harness h;
    auto gate = h.gate();
    std::atomic<int> extended{-1};
    std::atomic<bool> held{false};
    h.session->start(1.0, [&, gate](CaptureControl& c) {
        c.exposure_started();
        held = true;
        gate->wait();  // in the SDK, ignoring the cancel
        extended = c.extend_deadline(60s) ? 1 : 0;
    });
    REQUIRE(wait_until([&] { return held.load(); }));
    h.clock.advance(3s);  // the watchdog fails it while the body is still in the SDK
    REQUIRE(h.session->failure().has_value());
    gate->open();
    REQUIRE(wait_until([&] { return extended.load() != -1; }));
    CHECK(extended == 0);
    // The next exposure keeps its own deadline: 1 s + the 2 s margin.
    REQUIRE(wait_until([&] { return !h.session->busy(); }));
    auto p = std::make_shared<Probe>();
    h.session->start(1.0, polling_body(p));
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    REQUIRE(h.clock.wait_for_waiters(1, kBound));
    h.clock.advance(4s);
    CHECK(h.session->failure().has_value());
}

// Decision 0020 rule 7 (#1982): a camera that knows its actual exposure length (the shutter speed it set, a held bulb
// time) passes it to image_ready, and LastExposureDuration reads it. PercentCompleted still runs against the request.
TEST_CASE("CaptureSession - image_ready with an actual duration commits it", "[util][capture-session]") {
    Harness h;
    auto gate = h.gate();
    std::atomic<bool> held{false};
    std::atomic<int> accepted{-1};
    h.session->start(1.0, [&, gate](CaptureControl& c) {
        c.exposure_started();
        held = true;
        gate->wait();
        accepted = c.image_ready(frame(3), 0.25) ? 1 : 0;
    });
    REQUIRE(wait_until([&] { return held.load(); }));
    h.clock.advance(250ms);
    CHECK(h.session->percent_completed() == Catch::Approx(25.0));  // a quarter of the 1 s request, not all of 0.25 s
    gate->open();
    REQUIRE(wait_until([&] { return accepted.load() != -1; }));
    CHECK(accepted == 1);
    CHECK(h.session->image_ready());
    CHECK(h.session->last_exposure_duration() == Catch::Approx(0.25));
}

// open-astro#2896
TEST_CASE("CaptureSession - a reservation from another session is refused", "[util][capture-session][reserve]") {
    Harness h;
    Harness other;
    auto p = std::make_shared<Probe>();
    CaptureReservation foreign = other.session->reserve();
    std::string message;
    CHECK(error_code_of([&] { (void)h.session->start(std::move(foreign), 1.0, polling_body(p)); }, &message) ==
          AlpacaError::InvalidOperation);
    CHECK(message.find("start() needs a reservation from this session's reserve()") != std::string::npos);
    CHECK(h.session->camera_state() == CameraState::Idle);
    CHECK_FALSE(p->entered.load());
}

TEST_CASE("CaptureSession - a zero-length exposure reads 100 percent while exposing", "[util][capture-session]") {
    Harness h;
    auto p = std::make_shared<Probe>();
    h.session->start(0.0, polling_body(p));
    REQUIRE(wait_until([&] { return p->entered.load(); }));
    CHECK(h.session->camera_state() == CameraState::Exposing);
    CHECK(h.session->percent_completed() == Catch::Approx(100.0));
    h.session->abort();
}

TEST_CASE("CaptureSession - a body that throws a non-std exception fails the exposure", "[util][capture-session]") {
    Harness h;
    h.session->start(1.0, [](CaptureControl& c) {
        c.exposure_started();
        throw 2896;  // not a std::exception
    });
    REQUIRE(wait_until([&] { return h.session->failure().has_value(); }));
    CHECK(*h.session->failure() == "unknown exception");
}
