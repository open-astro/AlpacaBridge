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

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/qhy/qhy_camera_driver.h>
#include <alpacacore/vendor/qhy/qhy_filterwheel_driver.h>
#include <alpacacore/version.h>
#ifdef ALPACACORE_ENABLE_ZWO
#include <alpacacore/vendor/zwo/zwo_camera_driver.h>
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <functional>
#include <future>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <typeinfo>
#include <utility>
#include <vector>

#include "camera_disconnected_reads.h"
#include "camera_percent_cooler_checks.h"
#include "camera_pulse_guide_checks.h"
#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_qhy_sdk.h"
#include "fake_task_clock.h"
#include "locked_qhy_sdk.h"
#include "qhy_mutex_watch.h"

namespace {
using alpacacore::test::qhy_mutex_watch;
using alpacacore::test::QhyMutexWatch;

pthread_mutex_t* camera_state_lock(alpacacore::CameraDriver& camera) {
    // CanPulseGuide takes the camera state lock without calling the SDK, also while disconnected.
    QhyMutexWatch watch;
    (void)camera.get_can_pulse_guide();
    return watch.state_lock;
}
}  // namespace

extern "C" int __real_pthread_mutex_lock(pthread_mutex_t*);
extern "C" int __wrap_pthread_mutex_lock(pthread_mutex_t* mutex) {
    if (auto* watch = qhy_mutex_watch) {
        if (watch->state_lock == nullptr) watch->state_lock = mutex;
        if (watch->counted_lock == mutex) ++watch->counted_lock_entries;
        if (watch->state_lock == mutex) {
            watch->before_last_state_lock = watch->last_lock;
            if (++watch->state_lock_entries == 2) watch->before_second_state_lock = watch->last_lock;
            if (watch->pause) std::exchange(watch->pause, nullptr)->block();
        }
        watch->last_lock = mutex;
    }
    return __real_pthread_mutex_lock(mutex);
}

namespace {

using alpacacore::test::error_code_of;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::worker_code_of;

using alpacacore::test::FakeQHYSDK;
using alpacacore::test::LockedQHYSDK;
namespace AlpacaError = alpacacore::AlpacaError;

// Connect coverage runs over the SDK seam (issue #321). The real QHY SDK
// cannot initialise on a test runner at all -- its libusb hotplug init
// segfaults on a USB-less host -- so before the seam existed nothing in this
// file ever reached set_connected(true).
// One-camera fake, shared with the other QHY seam test files (issue #342):
// this was three verbatim copies, so a change to what a default test fake
// looks like had to be made in three places with nothing failing if it was
// made in two.
FakeQHYSDK make_fake(const std::string& id = "fake-qhy-0") { return FakeQHYSDK::with_one_camera(id); }

using alpacacore::vendor::qhy::QHYWorker;

// Holds the first start of one worker between building its thread and storing
// it (issue #510), through the driver's test-only QHYWorkerStartHook. Declare
// it before the driver: the destructor releases a held start, so a failing
// case cannot leave the connector parked while the driver is destroyed.
class WorkerStartGate {
public:
    explicit WorkerStartGate(QHYWorker which) : which_(which) {}
    WorkerStartGate(const WorkerStartGate&) = delete;
    WorkerStartGate& operator=(const WorkerStartGate&) = delete;
    ~WorkerStartGate() { release(); }

    alpacacore::vendor::qhy::QHYWorkerStartHook hook() {
        return [this](QHYWorker worker) {
            if (worker != which_) {
                return;
            }
            std::unique_lock<std::mutex> lock(mutex_);
            if (held_) {
                return;  // only the first start of this worker is held
            }
            held_ = true;
            cv_.notify_all();
            cv_.wait_for(lock, std::chrono::seconds(30), [this] { return released_; });
        };
    }

    bool wait_until_held() {
        std::unique_lock<std::mutex> lock(mutex_);
        return cv_.wait_for(lock, std::chrono::seconds(5), [this] { return held_; });
    }

    void release() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            released_ = true;
        }
        cv_.notify_all();
    }

private:
    const QHYWorker which_;
    std::mutex mutex_;
    std::condition_variable cv_;
    bool held_ = false;
    bool released_ = false;
};

// Joins a helper thread on every exit path, releasing the gate first so the
// join cannot wait on a start the gate still holds.
struct JoinOnExit {
    WorkerStartGate& gate;
    std::thread& thread;
    ~JoinOnExit() {
        gate.release();
        if (thread.joinable()) {
            thread.join();
        }
    }
};

using alpacacore::test::wait_until;

}  // namespace

TEST_CASE("QHY Camera Driver - Defaults", "[qhy][camera][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_camera_by_index(0, 0);

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Camera);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    // Construction does not query the SDK, so the model is still unknown.
    CHECK(driver->get_name() == "QHY Camera");
}

TEST_CASE("QHY Camera Driver - Device metadata", "[qhy][camera][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_camera_by_index(3, 1);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "QHY CCD Camera Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);  // ICameraV4 (Platform 7)
    CHECK(driver->get_unique_id() == "QHY_3");
}

TEST_CASE("QHY Camera Driver - Not connected throws", "[qhy][camera][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_camera_by_index(0, 0);

    require_alpaca_error([&] { driver->get_ccd_temperature(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_heat_sink_temperature(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_cooler_on(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_set_ccd_temperature(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_cooler_power(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_electrons_per_adu(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_fast_readout(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_fast_readout(false); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_full_well_capacity(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_gains(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_offsets(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_percent_completed(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_set_ccd_temperature(0.0); }, alpacacore::AlpacaError::NotConnected);
    for (const double setpoint :
         {-273.15, 60.01, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        CAPTURE(setpoint);
        require_alpaca_error([&] { driver->set_set_ccd_temperature(setpoint); }, alpacacore::AlpacaError::InvalidValue);
    }
    require_alpaca_error([&] { driver->set_cooler_on(true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_cooler_on(false); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("QHY Camera Driver - Disconnected state", "[qhy][camera][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_camera_by_index(0, 0);

    for (double duration : {-1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        require_alpaca_error([&] { driver->start_exposure(duration, true); }, AlpacaError::InvalidValue);
    }

    require_alpaca_error([&]() { (void)driver->get_camera_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_can_abort_exposure() == true);
    CHECK(driver->get_can_stop_exposure() == false);
    CHECK(driver->get_can_asymmetric_bin() == false);
}

TEST_CASE("QHY Camera Driver - Unsupported actions", "[qhy][camera][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_camera_by_index(0, 0);

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&] { (void)driver->action("anything", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { (void)driver->command_blind("", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->command_bool("", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->command_string("", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("QHY Camera Driver - Sub-exposure not supported", "[qhy][camera][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_camera_by_index(0, 0);

    require_alpaca_error([&] { (void)driver->get_sub_exposure_duration(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_sub_exposure_duration(1.0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("QHY Camera Driver - ASCOM Error Codes", "[qhy][camera][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_camera_by_index(0, 0);

    require_alpaca_error([&]() { driver->get_gain(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_gain(100); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_offset(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->start_exposure(1.0, true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->stop_exposure(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->abort_exposure(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->pulse_guide(0, 100); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_image_array(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_image_ready(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("QHY Camera Driver - State Machine Contracts", "[qhy][camera][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_camera_by_index(0, 0);

    require_alpaca_error([&]() { (void)driver->get_camera_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(driver->get_can_abort_exposure() == true);
    REQUIRE(driver->get_can_stop_exposure() == false);
}

// ── Connect path (over the SDK seam, issue #321) ────────────────────────────

TEST_CASE("QHY Camera Driver - Connects over the SDK seam", "[qhy][camera][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    int polling_starts = 0;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, [&](QHYWorker worker) {
        if (worker == QHYWorker::Telemetry || worker == QHYWorker::TempControl) {
            ++polling_starts;
        }
    });

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(polling_starts == 0);  // this fake camera has no cooler

    // The connect sequence the wrapper documents: open, init, then chip info
    // and the readout-mode enumeration.
    CHECK(fake.physical_opens == 1);
    CHECK(fake.init_calls == 1);
    CHECK(fake.call_count("get_chip_info") == 1);
    CHECK(fake.call_count("get_num_readout_modes") == 1);
    CHECK(driver->get_camera_x_size() == 64);
    CHECK(driver->get_camera_y_size() == 48);
    CHECK(driver->get_name() == "QHY FakeQHY600");
    CHECK(driver->get_sensor_name().empty());  // the SDK names the camera model, never the sensor part (#3911)
    CHECK(driver->get_num_x() == 64);
    CHECK(driver->get_num_y() == 48);
    CHECK(driver->get_readout_modes().size() == 2);

    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.physical_closes == 1);
    CHECK(fake.ref_count("fake-qhy-0") == 0);
    CHECK(fake.underflow_closes == 0);
}

// Falsified by: replacing the connection state passed to either pending-disconnect gate with a constant.
TEST_CASE("QHY Camera Driver - a Disconnect takes precedence over a held Connect", "[qhy][camera][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    alpacacore::test::Latch held;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "run_connection_task: entry connect=true") held.block();
                                       });
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);

    SECTION("synchronous Disconnect closes an already open camera before Connect resumes") {
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        driver->connect();
        REQUIRE(held.wait_entered());
        driver->set_connected(false);
        CHECK_FALSE(driver->get_connected());
        CHECK(fake.physical_closes == 1);

        held.release();
        REQUIRE(wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(5)));
        CHECK_FALSE(driver->get_connected());
        CHECK(fake.physical_opens == 1);
    }

    SECTION("queued Disconnect keeps a previously disconnected camera from opening") {
        driver->connect();
        REQUIRE(held.wait_entered());
        driver->disconnect();

        held.release();
        REQUIRE(wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(5)));
        CHECK_FALSE(driver->get_connected());
        CHECK(fake.physical_opens == 0);
    }

    SECTION("redundant Connect leaves a queued Disconnect for the task tail") {
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        driver->connect();
        REQUIRE(held.wait_entered());
        driver->disconnect();

        held.release();
        REQUIRE(wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(5)));
        CHECK_FALSE(driver->get_connected());
        CHECK(fake.physical_closes == 1);
    }
}

// Falsified by: initializing the fallback bit depth to nine instead of eight.
TEST_CASE("QHY Camera Driver - a camera without 16-bit control reports 8-bit MaxADU", "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.controls_available.erase(alpacacore::vendor::qhy::control::BITS16);
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_max_adu() == 255);
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - A failed connect rolls back the ref-counted open", "[qhy][camera][unit]") {
    // An unmatched open pins the handle for the life of the process: the CFW
    // driver shares the same open_count, so CloseQHYCCD would never fire.
    auto fake = make_fake();
    fake.throw_from.insert("set_bits_mode");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);

    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.physical_opens == 1);
    CHECK(fake.physical_closes == 1);  // rolled back
    CHECK(fake.ref_count("fake-qhy-0") == 0);
    CHECK(fake.underflow_closes == 0);
}

TEST_CASE("QHY Camera Driver - Reconnect reuses the driver cleanly", "[qhy][camera][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);

    driver->set_connected(true);
    driver->set_connected(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.physical_opens == 2);
    CHECK(fake.physical_closes == 1);

    driver->set_connected(false);
    CHECK(fake.physical_opens == fake.physical_closes);
    CHECK(fake.underflow_closes == 0);
}

// A Disconnect with nothing to tear down returns before the teardown, so it never waits on a cooler-off cleanup.
TEST_CASE("QHY Camera Driver - a Disconnect of a disconnected camera runs no teardown", "[qhy][camera][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    int teardowns = 0;
    alpacacore::vendor::qhy::seams_for_testing(*driver).disconnect_stop.set([&] { ++teardowns; });
    driver->set_connected(false);
    CHECK(teardowns == 0);
    driver->set_connected(true);
    driver->set_connected(false);
    REQUIRE(teardowns == 1);
    driver->set_connected(false);
    CHECK(teardowns == 1);
}

TEST_CASE("QHY Camera Driver - aborting and destroying an idle camera never cancels an SDK exposure",
          "[qhy][camera][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    {
        auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
        driver->set_connected(true);
        REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Idle);

        driver->abort_exposure();
        CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
        CHECK(fake.call_count("cancel_exposure") == 0);
    }
    CHECK(fake.call_count("cancel_exposure") == 0);
    CHECK(fake.physical_closes == 1);
    CHECK(fake.ref_count("fake-qhy-0") == 0);
}

TEST_CASE("QHY Camera Driver - Connecting an unknown camera id fails and leaks nothing", "[qhy][camera][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "not-a-camera", sdk);

    // DriverException, not NotConnected: the real OpenQHYCCD returning null
    // for an unrecognized id has no "not connected" concept, only "the open
    // failed" (matches QHYSDKWrapper::open_camera()).
    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.physical_opens == 0);
    CHECK(fake.underflow_closes == 0);
}

TEST_CASE("QHY Camera Driver - An uninitialised SDK resource fails the connect", "[qhy][camera][unit]") {
    // The failure mode issue #321 is about: on real hardware this path is only
    // reachable by crashing the process inside libqhyccd.
    auto fake = make_fake();
    fake.sdk_resource_available = false;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);

    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.physical_opens == 0);
}

TEST_CASE("QHY Camera Driver - Gain and offset round-trip while connected", "[qhy][camera][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);

    driver->set_gain(42);
    CHECK(driver->get_gain() == 42);
    driver->set_offset(17);
    CHECK(driver->get_offset() == 17);
    CHECK(driver->get_gain_min() == 0);
    CHECK(driver->get_gain_max() == 100);
    for (const int endpoint : {0, 100}) {
        CAPTURE(endpoint);
        REQUIRE_NOTHROW(driver->set_gain(endpoint));
        CHECK(driver->get_gain() == endpoint);
    }
    for (const int endpoint : {0, 255}) {
        CAPTURE(endpoint);
        REQUIRE_NOTHROW(driver->set_offset(endpoint));
        CHECK(driver->get_offset() == endpoint);
    }

    require_alpaca_error([&]() { driver->set_gain(1000); }, alpacacore::AlpacaError::InvalidValue);

    driver->set_connected(false);
    CHECK(fake.underflow_closes == 0);
}

TEST_CASE("QHY Camera Driver - Gain and offset the SDK cannot read throw DriverException", "[qhy][camera][unit]") {
    // Issue #510: get_param() answers the QHYCCD_ERROR sentinel (about 4.29e9)
    // for an unsupported control or a failed read, and static_cast<int> of a
    // double outside int's range is undefined behaviour -- in practice a
    // garbage Gain/Offset handed to the client as if the camera reported it.
    using alpacacore::vendor::qhy::control::GAIN;
    using alpacacore::vendor::qhy::control::OFFSET;
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // An uncooled camera's only worker is the USB check, whose first run is 1 s after the connect (#3897), so
    // editing the fake directly here does not race the driver.
    const auto require_driver_exception = [&](const std::function<int()>& read, const std::string& control_name) {
        try {
            const int value = read();
            FAIL("Expected AlpacaException, got " << value);
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(ex.what()) == "QHY SDK returned no value for " + control_name);
        }
    };

    fake.params.erase(GAIN);
    fake.params.erase(OFFSET);
    driver->set_connected(false);
    driver->set_connected(true);
    require_driver_exception([&]() { return driver->get_gain(); }, "Gain");
    require_driver_exception([&]() { return driver->get_offset(); }, "Offset");

    // Not only the sentinel: any value no int can hold is refused, and so is
    // a non-finite one.
    fake.params[GAIN] = 1e12;
    fake.params[OFFSET] = -1e12;
    driver->set_connected(false);
    driver->set_connected(true);
    require_driver_exception([&]() { return driver->get_gain(); }, "Gain");
    require_driver_exception([&]() { return driver->get_offset(); }, "Offset");
    fake.params[GAIN] = std::numeric_limits<double>::quiet_NaN();
    fake.params[OFFSET] = std::numeric_limits<double>::infinity();
    driver->set_connected(false);
    driver->set_connected(true);
    require_driver_exception([&]() { return driver->get_gain(); }, "Gain");
    require_driver_exception([&]() { return driver->get_offset(); }, "Offset");

    // A readable value still converts.
    fake.params[GAIN] = 42.0;
    fake.params[OFFSET] = 17.0;
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(driver->get_gain() == 42);
    CHECK(driver->get_offset() == 17);

    driver->set_connected(false);
    fake.param_ranges[GAIN].available = false;
    fake.param_ranges[OFFSET].available = false;
    driver->set_connected(true);
    require_alpaca_error([&] { driver->get_gain_min(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->get_gain_max(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->get_offset_min(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->get_offset_max(); }, alpacacore::AlpacaError::PropertyNotImplemented);
}

TEST_CASE("QHY Camera Driver - Connecting by index with no cameras detected fails", "[qhy][camera][unit]") {
    // The empty-enumeration branch of resolve_camera_id_locked() -- unreachable
    // by the by-id factory, only exercisable through _by_index.
    FakeQHYSDK fake;  // no cameras added
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera_by_index(0, 0, sdk);

    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.physical_opens == 0);
}

TEST_CASE("QHY Camera Driver - Connecting by an out-of-range index fails and leaks nothing", "[qhy][camera][unit]") {
    const int index = GENERATE(-1, 1, 5);
    CAPTURE(index);
    auto fake = make_fake();  // exactly one camera, index 0
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera_by_index(0, index, sdk);

    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::InvalidValue);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.physical_opens == 0);
    CHECK(fake.underflow_closes == 0);
}

TEST_CASE("QHY Camera Driver - Connecting by index resolves the id and connects", "[qhy][camera][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera_by_index(0, 0, sdk);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.physical_opens == 1);
    CHECK(fake.last_opened_id == "fake-qhy-0");
    CHECK(driver->get_name() == "QHY FakeQHY600");
    CHECK(fake.call_count("get_camera_model") == 0);

    driver->set_connected(false);
    CHECK(fake.physical_closes == 1);
}

TEST_CASE("QHY Camera Driver - reconnect by index keeps the camera ID when enumeration order changes",
          "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.cameras.push_back(FakeQHYSDK::default_camera("fake-qhy-1", "FakeQHY268"));
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera_by_index(0, 0, sdk);

    driver->set_connected(true);
    REQUIRE(fake.last_opened_id == "fake-qhy-0");
    driver->set_connected(false);
    std::swap(fake.cameras[0], fake.cameras[1]);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.last_opened_id == "fake-qhy-0");
    CHECK(fake.call_count("enumerate_cameras") == 1);
    CHECK(fake.ref_count("fake-qhy-0") == 1);
    CHECK(fake.ref_count("fake-qhy-1") == 0);
}

TEST_CASE("QHY Camera Driver - an empty SDK version omits the DriverInfo suffix", "[qhy][camera][unit]") {
    // The real wrapper returns "" until the SDK resource comes up, which is
    // the branch get_driver_info()/get_device_sdk_version() special-case so
    // DriverInfo never renders a malformed "(SDK )". Reachable only because
    // the fake's version string is settable.
    auto fake = make_fake();
    fake.sdk_version = "";
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);

    CHECK(driver->get_driver_info() == "AlpacaCore QHY Camera Driver");
    CHECK_FALSE(driver->get_device_sdk_version().has_value());
}

TEST_CASE("QHY Camera Driver - a populated SDK version is surfaced in both places", "[qhy][camera][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);

    CHECK(driver->get_driver_info() == "AlpacaCore QHY Camera Driver (SDK fake-qhy-1.0)");
    REQUIRE(driver->get_device_sdk_version().has_value());
    CHECK(*driver->get_device_sdk_version() == "fake-qhy-1.0");
}

TEST_CASE("QHY Camera Driver - CCDTemperature is readable right after connect", "[qhy][camera][unit]") {
    // Observe the seed before the first telemetry poll can overwrite it (#941).
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    LockedQHYSDK sdk(fake);
    WorkerStartGate gate(QHYWorker::Telemetry);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, gate.hook());

    std::thread connector([&] { driver->set_connected(true); });
    JoinOnExit join_connector{gate, connector};
    REQUIRE(gate.wait_until_held());
    REQUIRE(driver->get_connected());

    CHECK(driver->get_ccd_temperature() == Catch::Approx(-5.0));
    gate.release();
    connector.join();
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - a failed connect-time CURTEMP read keeps CCDTemperature an error",
          "[qhy][camera][unit]") {
    // open-astro#941. The seed read failing must neither fail the connect nor
    // be replaced by the setpoint or a fixed number.
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    fake.throw_from.insert("get_param");
    LockedQHYSDK sdk(fake);
    WorkerStartGate gate(QHYWorker::Telemetry);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, gate.hook());

    std::thread connector([&] { driver->set_connected(true); });
    JoinOnExit join_connector{gate, connector};
    // Observe the connect-time result before the polling worker can replace it.
    REQUIRE(gate.wait_until_held());
    REQUIRE(driver->get_connected());

    require_alpaca_error([&] { (void)driver->get_ccd_temperature(); }, alpacacore::AlpacaError::InvalidOperation);
    gate.release();
    connector.join();
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - a disconnect inside a telemetry start does not strand telemetry",
          "[qhy][camera][unit]") {
    // Issue #510. start_telemetry_thread() publishes the new generation's stop
    // flag under mutex_ but stores the thread only at the end. A disconnect in
    // between moved out an empty telemetry_thread_ and stopped the generation;
    // the start then stored a joinable thread whose worker had already exited,
    // and every later start returned at the joinable() guard, so CCDTemperature
    // never updated again for the life of the driver.
    using alpacacore::vendor::qhy::control::CURTEMP;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    // The temp worker ramps CURTEMP toward the setpoint; a negligible step
    // keeps the value this case plants readable.
    fake.temp_settle_step_c = 1e-9;
    LockedQHYSDK sdk(fake);
    WorkerStartGate gate(QHYWorker::Telemetry);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, gate.hook());

    std::thread connector([&]() { driver->set_connected(true); });
    JoinOnExit join_connector{gate, connector};
    REQUIRE(gate.wait_until_held());
    REQUIRE(driver->get_connected());  // connected_ is stored before the workers start

    driver->set_connected(false);
    gate.release();
    connector.join();
    REQUIRE_FALSE(driver->get_connected());

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    // Planted after the reconnect, so only a worker of the new generation can
    // report it: neither the setpoint fallback (0.0) nor the first
    // generation's reading (-5.0) matches.
    sdk.set_param("fake-qhy-0", CURTEMP, 12.5);
    // Until the new worker's first poll lands the getter raises InvalidOperation
    // instead of answering a placeholder, so a throw counts as "not yet".
    CHECK(wait_until([&]() {
        try {
            return std::abs(driver->get_ccd_temperature() - 12.5) < 1e-3;
        } catch (const alpacacore::AlpacaException&) {
            return false;
        }
    }));

    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - a disconnect inside a temperature-worker start does not strand it",
          "[qhy][camera][unit]") {
    // Issue #510, the temp-control worker: same publish-then-store shape as
    // telemetry (and the cooler-off worker moves temp_thread_ out too), so a
    // stop landing in the window stranded cooler regulation the same way.
    using alpacacore::vendor::qhy::control::CURTEMP;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    LockedQHYSDK sdk(fake);
    WorkerStartGate gate(QHYWorker::TempControl);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, gate.hook());

    std::thread connector([&]() { driver->set_connected(true); });
    JoinOnExit join_connector{gate, connector};
    REQUIRE(gate.wait_until_held());
    REQUIRE(driver->get_connected());

    driver->set_connected(false);
    gate.release();
    connector.join();
    REQUIRE_FALSE(driver->get_connected());

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_cooler_on());
    // Only the temp worker calls control_temp(), which steps CURTEMP toward
    // the setpoint (0.0) on every call; nothing else writes it. A live worker
    // moves the planted value within a second or so.
    sdk.set_param("fake-qhy-0", CURTEMP, 10.0);
    CHECK(wait_until([&]() { return sdk.get_param("fake-qhy-0", CURTEMP) < 10.0; }));

    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - a stale telemetry start released after a reconnect leaves the new poll running",
          "[qhy][camera][unit]") {
    // Issue #1736 review: a starter that passed its generation check and then
    // stalled must exit even if the replacement has not started polling yet.
    using alpacacore::vendor::qhy::control::CURTEMP;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    fake.temp_settle_step_c = 1e-9;
    LockedQHYSDK sdk(fake);
    WorkerStartGate old_start(QHYWorker::Telemetry);
    WorkerStartGate new_start(QHYWorker::Telemetry);
    std::atomic<int> starts{0};
    std::atomic<int> launches{0};
    std::atomic<bool> stale_worker_finished{false};
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, [&](QHYWorker worker) {
        if (worker == QHYWorker::Telemetry) {
            auto& gate = ++starts == 1 ? old_start : new_start;
            gate.hook()(worker);
        }
    });
    alpacacore::vendor::qhy::seams_for_testing(*driver).telemetry_spawn.set([&](std::function<void()> run) {
        const bool stale = ++launches == 1;
        return std::thread([&, run = std::move(run), stale] {
            run();
            if (stale) stale_worker_finished = true;
        });
    });

    std::thread connector([&]() { driver->set_connected(true); });
    JoinOnExit join_connector{old_start, connector};
    REQUIRE(old_start.wait_until_held());
    driver->set_connected(false);
    std::thread reconnector([&]() { driver->set_connected(true); });
    JoinOnExit join_reconnector{new_start, reconnector};
    const bool reconnected = wait_until([&] { return driver->get_connected(); }, std::chrono::seconds(2));
    old_start.release();
    const bool stale_exited = wait_until([&] { return stale_worker_finished.load(); }, std::chrono::seconds(2));
    new_start.release();
    connector.join();
    reconnector.join();
    REQUIRE(reconnected);
    CHECK(stale_exited);
    REQUIRE(driver->get_connected());
    sdk.set_param("fake-qhy-0", CURTEMP, 12.5);
    CHECK(wait_until([&]() {
        try {
            return std::abs(driver->get_ccd_temperature() - 12.5) < 1e-3;
        } catch (const alpacacore::AlpacaException&) {
            return false;
        }
    }));
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - BinX write during an exposure fails at once", "[qhy][camera][unit][cc05]") {
    std::atomic<bool> armed{false};
    std::atomic<bool> in_frame{false};
    std::atomic<bool> release{false};
    auto fake = alpacacore::test::FakeQHYSDK::with_one_camera();
    // Model the production wrapper: the frame download holds the per-handle call
    // mutex for the whole frame (LockedQHYSDK's one mutex plays that role).
    fake.before_call = [&](const std::string& fn) {
        if (armed.load() && fn == "get_single_frame") {
            in_frame = true;
            while (!release.load()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    };
    alpacacore::test::LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    armed = true;
    driver->start_exposure(1.0, true);
    REQUIRE(wait_until([&]() { return in_frame.load(); }));

    std::atomic<int> bin_code{-2};  // -2 = still blocked
    std::thread binner([&] {
        try {
            driver->set_bin_x(2);
            bin_code = -1;
        } catch (const alpacacore::AlpacaException& e) {
            bin_code = e.error_code();
        }
    });
    std::atomic<bool> state_done{false};
    std::thread reader([&] {
        (void)driver->get_camera_state();
        state_done = true;
    });
    const bool state_ok = wait_until([&]() { return state_done.load(); });
    const bool bin_done = wait_until([&]() { return bin_code.load() != -2; });
    const int code = bin_code.load();
    release = true;
    binner.join();
    reader.join();
    CHECK(state_ok);
    CHECK(bin_done);
    CHECK(code == alpacacore::AlpacaError::InvalidOperation);
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - a failed exposure is raised by ImageReady and ImageArray", "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.frame_ok = false;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->start_exposure(0.1, true);
    REQUIRE(wait_until([&] { return error_code_of([&] { (void)driver->get_image_ready(); }) != 0; }));
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == alpacacore::AlpacaError::DriverException);
    CHECK(error_code_of([&] { (void)driver->get_image_array(); }) == alpacacore::AlpacaError::DriverException);
    // The next StartExposure clears the stored failure.
    fake.frame_ok = true;
    driver->start_exposure(0.05, true);
    CHECK(wait_until([&] { return error_code_of([&] { (void)driver->get_image_ready(); }) == 0; }));
    driver->set_connected(false);
}

namespace {

std::string not_connected_text(const std::function<void()>& fn) {
    try {
        fn();
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::NotConnected);
        return e.what();
    }
    FAIL("expected NotConnected");
    return {};
}

}  // namespace

// Issue #2292: get_single_frame was the one SDK call in the exposure worker outside a try/catch, so a throw from it
// (the wrapper's NotConnected for a closed handle) left the raw std::thread body and ended the process in
// std::terminate. It is caught like every other SDK call. Since #3254 that NotConnected from a device call is also a
// lost link (decision 0009 point 2(a)): the exposure fails with the SDK's text as the loss reason.
TEST_CASE("QHY Camera Driver - a throwing frame read fails the exposure instead of ending the process (#2292)",
          "[qhy][camera][unit][issue2292]") {
    auto fake = make_fake();
    fake.frame_throw = "QHY camera not open: fake-qhy-0";
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->start_exposure(0.1, true);
    REQUIRE(wait_until([&] { return !driver->get_connected(); }));
    CHECK(driver->get_link_fault().find("QHY camera not open: fake-qhy-0") != std::string::npos);
    CHECK(not_connected_text([&] { (void)driver->get_image_ready(); }).find("QHY camera not open: fake-qhy-0") !=
          std::string::npos);
    // The next Connect relinks and its StartExposure runs clean.
    fake.frame_throw.reset();
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    CHECK(wait_until([&] { return error_code_of([&] { (void)driver->get_image_ready(); }) == 0; }));
    driver->set_connected(false);
}

// ICameraV4: LastExposure* raise InvalidOperation until an image has been successfully acquired (issue #1477).
TEST_CASE("QHY Camera Driver - LastExposure values follow successful images only", "[qhy][camera][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    const auto failed = [&] { return error_code_of([&] { (void)driver->get_image_ready(); }) != 0; };

    SECTION("before any exposure") { alpacacore::test::require_last_exposure_unset(*driver); }
    SECTION("a failed first exposure publishes nothing") {
        fake.frame_ok = false;
        driver->start_exposure(0.01, true);
        REQUIRE(wait_until(failed));
        alpacacore::test::require_last_exposure_unset(*driver);
    }
    SECTION("a later failure keeps the earlier success") {
        driver->start_exposure(0.05, true);
        REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
        const auto start = driver->get_last_exposure_start_time();
        CHECK(driver->get_last_exposure_duration() == 0.05);
        fake.frame_ok = false;
        driver->start_exposure(0.07, true);
        REQUIRE(wait_until(failed));
        CHECK(driver->get_last_exposure_duration() == 0.05);
        CHECK(driver->get_last_exposure_start_time() == start);
    }
    driver->set_connected(false);
}

// Decision 0020 rule 3 (#1736): a kept failure is cleared by the next StartExposure or a reconnect, not by an
// AbortExposure that finds nothing exposing (the driver used to clear it there).
TEST_CASE("QHY Camera Driver - AbortExposure keeps a failure from a completed exposure until the next StartExposure",
          "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.frame_ok = false;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->start_exposure(0.1, true);
    REQUIRE(wait_until([&] { return error_code_of([&] { (void)driver->get_image_ready(); }) != 0; }));

    driver->abort_exposure();
    std::string message;
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message == "The camera failed to deliver the frame");
    CHECK(error_code_of([&] { (void)driver->get_image_array(); }) == alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    fake.frame_ok = true;
    driver->start_exposure(0.05, true);
    CHECK(wait_until([&] { return error_code_of([&] { (void)driver->get_image_ready(); }) == 0; }));
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - malformed SDK frame never publishes ImageReady and recovers", "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.frame_width = 0;
    fake.read_directly = true;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->start_exposure(0.05, true);

    REQUIRE(wait_until([&] {
        return error_code_of([&] { (void)driver->get_image_ready(); }) == alpacacore::AlpacaError::DriverException;
    }));
    const int array_error = error_code_of([&] { (void)driver->get_image_array(); });
    INFO("ImageArray error=" << array_error << "; camera state=" << static_cast<int>(driver->get_camera_state()));
    CHECK(array_error == alpacacore::AlpacaError::DriverException);

    fake.frame_width.reset();
    fake.frame_bpp = 12;
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] {
        return error_code_of([&] { (void)driver->get_image_ready(); }) == alpacacore::AlpacaError::DriverException;
    }));

    fake.frame_bpp.reset();
    fake.mem_length_override = 1;
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] {
        return error_code_of([&] { (void)driver->get_image_ready(); }) == alpacacore::AlpacaError::DriverException;
    }));

    fake.mem_length_override.reset();
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] {
        try {
            return driver->get_image_ready();
        } catch (const alpacacore::AlpacaException&) {
            return false;
        }
    }));
    const auto image = driver->get_image_array();
    CHECK(image.rank == 2);
    CHECK(image.width > 0);
    CHECK(image.height > 0);
    CHECK(image.data.size() == static_cast<std::size_t>(image.width) * image.height);
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - frame capacity accounts for every row, channel and sample byte", "[qhy][camera][unit]") {
    const bool rgb = GENERATE(false, true);
    CAPTURE(rgb);
    auto fake = make_fake();
    fake.read_directly = true;
    fake.frame_width = 2;
    fake.frame_height = 3;
    fake.frame_channels = rgb ? 3 : 1;
    fake.frame_bpp = rgb ? 8 : 16;
    fake.mem_length_override = 6;  // Six pixels require 18 bytes for RGB or 12 bytes for 16-bit mono.
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->set_num_x(2);
    driver->set_num_y(3);

    driver->start_exposure(0.05, true);
    std::string message;
    REQUIRE(wait_until([&] { return error_code_of([&] { (void)driver->get_image_ready(); }, &message) != 0; }));
    CHECK(message == "Camera returned invalid image data: frame exceeds reported buffer capacity");
}

TEST_CASE("QHY Camera Driver - StartExposure passes the requested ROI and binning to the SDK", "[qhy][camera][unit]") {
    struct ObservedSDK : LockedQHYSDK {
        using LockedQHYSDK::LockedQHYSDK;

        std::array<uint32_t, 2> binning{};
        std::array<uint32_t, 4> region{};

        void set_bin_mode(const std::string& id, uint32_t x, uint32_t y) override {
            binning = {x, y};
            LockedQHYSDK::set_bin_mode(id, x, y);
        }
        void set_resolution(const std::string& id, uint32_t x, uint32_t y, uint32_t width, uint32_t height) override {
            region = {x, y, width, height};
            LockedQHYSDK::set_resolution(id, x, y, width, height);
        }
    };
    auto fake = make_fake();
    fake.read_directly = true;
    ObservedSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->set_bin_x(2);
    driver->set_num_x(8);
    driver->set_num_y(6);
    driver->set_start_x(3);
    driver->set_start_y(4);
    CHECK(driver->get_start_x() == 3);
    CHECK(driver->get_start_y() == 4);

    sdk.binning = {};
    sdk.region = {};
    driver->start_exposure(0.05, true);
    CHECK(sdk.binning == std::array<uint32_t, 2>{2, 2});
    CHECK(sdk.region == std::array<uint32_t, 4>{3, 4, 8, 6});
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
}

TEST_CASE("QHY Camera Driver - StartExposure validates the ROI against the binned sensor edges",
          "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.read_directly = true;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->set_bin_x(2);
    driver->set_num_x(8);
    driver->set_num_y(6);
    const int right_edge_start = driver->get_camera_x_size() / 2 - driver->get_num_x();
    const int bottom_edge_start = driver->get_camera_y_size() / 2 - driver->get_num_y();
    driver->set_start_x(right_edge_start);
    driver->set_start_y(bottom_edge_start);

    const int resolution_calls = fake.call_count("set_resolution");
    SECTION("One column past the right edge") {
        driver->set_start_x(right_edge_start + 1);
        require_alpaca_error([&] { driver->start_exposure(0.05, true); }, AlpacaError::InvalidValue);
        driver->set_start_x(right_edge_start);
    }
    SECTION("One row past the bottom edge") {
        driver->set_start_y(bottom_edge_start + 1);
        require_alpaca_error([&] { driver->start_exposure(0.05, true); }, AlpacaError::InvalidValue);
        driver->set_start_y(bottom_edge_start);
    }
    CHECK(fake.call_count("set_resolution") == resolution_calls);

    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
}

TEST_CASE("QHY Camera Driver - malformed exposure failure clears on reconnect", "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.frame_width = 0;
    fake.read_directly = true;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] {
        return error_code_of([&] { (void)driver->get_image_ready(); }) == alpacacore::AlpacaError::DriverException;
    }));

    driver->set_connected(false);
    driver->set_connected(true);
    CHECK_FALSE(driver->get_image_ready());
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - positive short SDK frame is zero-padded to requested ROI", "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.frame_width = 2;
    fake.frame_height = 2;
    fake.frame_bytes = {1, 0, 2, 0, 3, 0, 4, 0};  // little-endian uint16, as the SDK delivers
    fake.read_directly = true;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->set_num_x(4);
    driver->set_num_y(3);
    driver->start_exposure(0.05, true);

    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    const auto image = driver->get_image_array();
    CHECK(image.width == 4);
    CHECK(image.height == 3);
    CHECK(image.rank == 2);
    CHECK(image.data == std::vector<std::int32_t>{1, 2, 0, 0, 3, 4, 0, 0, 0, 0, 0, 0});
    driver->set_connected(false);
}

// The SDK writes native little-endian uint16 samples; the driver once read them
// high byte first, which swapped every pixel of a real QHY5III585M frame into
// noise (ringed stars, nothing for a star detector to find). Values above 255
// make the two byte orders distinguishable -- {1,0} reads as 1 either way only
// when the high byte is zero, so this case uses a full 16-bit spread.
TEST_CASE("QHY Camera Driver - 16-bit samples are read little-endian (low byte first)", "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.frame_width = 2;
    fake.frame_height = 2;
    fake.frame_bytes = {0x34, 0x12, 0xFF, 0xFF, 0x00, 0x80, 0x01, 0x00};
    fake.read_directly = true;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->set_num_x(2);
    driver->set_num_y(2);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    const auto image = driver->get_image_array();
    CHECK(image.width == 2);
    CHECK(image.height == 2);
    CHECK(image.data == std::vector<std::int32_t>{0x1234, 65535, 32768, 1});
    driver->set_connected(false);
}

// The QHY SDK API manual ("Image data structure") says RGB24 frames from
// GetQHYCCDSingleFrame are BGR: bytes 0..2 are B, G, R of the first pixel.
// Alpaca colour planes are R, G, B, so the driver must swap like ZWO, SVBONY
// and Player One do (#2689).
TEST_CASE("QHY Camera Driver - 3-channel 8-bit frames are BGR and come out as RGB planes", "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.frame_width = 2;
    fake.frame_height = 1;
    fake.frame_bpp = 8;
    fake.frame_channels = 3;
    fake.mem_length_override = 6;
    fake.frame_bytes = {10, 20, 30, 40, 50, 60};  // B,G,R of pixel 0, then B,G,R of pixel 1
    fake.read_directly = true;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->set_num_x(2);
    driver->set_num_y(1);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    const auto image = driver->get_image_array();
    CHECK(image.width == 2);
    CHECK(image.height == 1);
    REQUIRE(image.rank == 3);
    // Per pixel: plane 0 = R, plane 1 = G, plane 2 = B.
    CHECK(image.data == std::vector<std::int32_t>{30, 20, 10, 60, 50, 40});
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - ImageArray keeps the completed frame's NumX after NumX changes", "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.frame_width = 2;
    fake.frame_height = 2;
    fake.frame_bytes = {1, 0, 2, 0, 3, 0, 4, 0};  // little-endian uint16, as the SDK delivers
    fake.read_directly = true;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->set_num_x(4);
    driver->set_num_y(3);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));

    driver->set_num_x(2);
    const auto image = driver->get_image_array();
    CHECK(image.width == 4);
    CHECK(image.height == 3);
    CHECK(image.data == std::vector<std::int32_t>{1, 2, 0, 0, 3, 4, 0, 0, 0, 0, 0, 0});
    driver->set_connected(false);
}

// open-astro#1678: a readout mode change used to reset NumX/NumY to the unbinned
// sensor while keeping BinX, so StartExposure refused its own geometry.
TEST_CASE("QHY Camera Driver - a readout mode change keeps binning and sizes the ROI to it", "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.read_directly = true;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->set_bin_x(2);
    const int bin_mode_writes = fake.call_count("set_bin_mode");

    driver->set_readout_mode(1);
    CHECK(driver->get_bin_x() == 2);
    CHECK(driver->get_bin_y() == 2);
    CHECK(driver->get_num_x() == driver->get_camera_x_size() / 2);
    CHECK(driver->get_num_y() == driver->get_camera_y_size() / 2);
    CHECK(driver->get_start_x() == 0);
    CHECK(driver->get_start_y() == 0);
    // The re-initialization behind a mode change may reset the SDK bin mode.
    CHECK(fake.call_count("set_bin_mode") == bin_mode_writes + 1);

    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - ImageArray keeps the completed frame's NumY after NumY changes", "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.frame_width = 2;
    fake.frame_height = 2;
    fake.frame_bytes = {1, 0, 2, 0, 3, 0, 4, 0};  // little-endian uint16, as the SDK delivers
    fake.read_directly = true;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->set_num_x(4);
    driver->set_num_y(3);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));

    driver->set_num_y(1);
    const auto image = driver->get_image_array();
    CHECK(image.width == 4);
    CHECK(image.height == 3);
    CHECK(image.data == std::vector<std::int32_t>{1, 2, 0, 0, 3, 4, 0, 0, 0, 0, 0, 0});
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - aborting a pending download leaves ImageReady false without an error",
          "[qhy][camera][unit]") {
    auto fake = make_fake();
    std::mutex gate_mutex;
    std::condition_variable gate_cv;
    bool download_entered = false;
    bool release_download = false;
    fake.before_call = [&](const std::string& fn) {
        std::unique_lock<std::mutex> lock(gate_mutex);
        if (fn == "get_single_frame") {
            download_entered = true;
            gate_cv.notify_all();
            gate_cv.wait(lock, [&] { return release_download; });
        } else if (fn == "cancel_exposure") {
            release_download = true;
            gate_cv.notify_all();
        }
    };
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    {
        std::unique_lock<std::mutex> lock(gate_mutex);
        CHECK(gate_cv.wait_for(lock, std::chrono::seconds(2), [&] { return download_entered; }));
    }
    driver->abort_exposure();
    CHECK_FALSE(driver->get_image_ready());
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - StopExposure is not supported and AbortExposure keeps a finished frame",
          "[qhy][camera][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    CHECK_FALSE(driver->get_can_stop_exposure());
    CHECK(driver->get_can_abort_exposure());
    require_alpaca_error([&] { driver->stop_exposure(); }, alpacacore::AlpacaError::MethodNotImplemented);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    driver->abort_exposure();
    CHECK(driver->get_image_ready());
    CHECK(error_code_of([&] { (void)driver->get_last_exposure_duration(); }) == 0);
    driver->set_connected(false);
}

// Issue #1277: SensorName is "" when the chip info could not be read, never a "QHY Sensor" placeholder.
TEST_CASE("QHY Camera Driver - SensorName is empty when chip info is unreadable", "[qhy][camera][unit]") {
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    fake.chip_info_available = false;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.call_count("get_chip_info") == 1);
    CHECK(driver->get_sensor_name().empty());
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - HeatSinkTemperature, ElectronsPerADU and FullWellCapacity are not implemented",
          "[qhy][camera][unit]") {
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    REQUIRE(wait_until([&] { return error_code_of([&] { (void)driver->get_ccd_temperature(); }) == 0; }));
    require_alpaca_error([&] { (void)driver->get_heat_sink_temperature(); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)driver->get_electrons_per_adu(); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)driver->get_full_well_capacity(); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
    for (const auto& s : driver->get_device_state()) {
        CHECK(s.name != "HeatSinkTemperature");
        CHECK(s.name != "ElectronsPerADU");
        CHECK(s.name != "FullWellCapacity");
    }
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - CCDTemperature is not invented", "[qhy][camera][unit]") {
    SECTION("uncooled camera") {
        auto fake = make_fake();
        LockedQHYSDK sdk(fake);
        auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
        driver->set_connected(true);
        require_alpaca_error([&] { (void)driver->get_ccd_temperature(); },
                             alpacacore::AlpacaError::PropertyNotImplemented);
        for (const auto& s : driver->get_device_state()) CHECK(s.name != "CCDTemperature");
        driver->set_connected(false);
    }
    SECTION("cooled camera without a CURTEMP control") {
        auto fake = FakeQHYSDK::with_one_cooled_camera();
        fake.controls_available.erase(alpacacore::vendor::qhy::control::CURTEMP);
        fake.params.erase(alpacacore::vendor::qhy::control::CURTEMP);
        LockedQHYSDK sdk(fake);
        auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
        driver->set_connected(true);
        CHECK(wait_until([&] {
            return error_code_of([&] { (void)driver->get_ccd_temperature(); }) ==
                   alpacacore::AlpacaError::PropertyNotImplemented;
        }));
        driver->set_connected(false);
    }
    SECTION("a good reading is dropped once the CURTEMP read starts failing") {
        std::atomic<bool> fail_reads{false};
        auto fake = FakeQHYSDK::with_one_cooled_camera();
        fake.before_call = [&](const std::string& fn) {
            if (fail_reads.load() && fn == "get_param") {
                throw alpacacore::AlpacaException("fake: injected failure in get_param",
                                                  alpacacore::AlpacaError::DriverException);
            }
        };
        LockedQHYSDK sdk(fake);
        auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
        driver->set_connected(true);
        REQUIRE(wait_until([&] { return error_code_of([&] { (void)driver->get_ccd_temperature(); }) == 0; }));
        fail_reads = true;
        CHECK(wait_until([&] {
            return error_code_of([&] { (void)driver->get_ccd_temperature(); }) ==
                   alpacacore::AlpacaError::InvalidOperation;
        }));
        driver->set_connected(false);
    }
}

TEST_CASE("QHY Camera Driver - StartExposure above ExposureMax is InvalidValue", "[qhy][camera][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    require_alpaca_error([&] { driver->start_exposure(driver->get_exposure_max() + 1000.0, true); },
                         alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - ImageArray during an exposure is InvalidOperation at once", "[qhy][camera][unit]") {
    std::atomic<bool> armed{false};
    std::atomic<bool> in_frame{false};
    std::atomic<bool> release{false};
    auto fake = make_fake();
    fake.before_call = [&](const std::string& fn) {
        if (armed.load() && fn == "get_single_frame") {
            in_frame = true;
            while (!release.load()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    };
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    armed = true;
    driver->start_exposure(1.0, true);
    REQUIRE(wait_until([&] { return in_frame.load(); }));
    const auto t0 = std::chrono::steady_clock::now();
    int code = 0;
    bool asked_too_early = false;
    try {
        (void)driver->get_image_array();
    } catch (const alpacacore::AlpacaException& e) {
        code = e.error_code();
        asked_too_early = e.is_asked_too_early();
    }
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0);
    release = true;
    CHECK(code == alpacacore::AlpacaError::InvalidOperation);
    // Issue #1167: the "poll ImageReady" answer is logged at DEBUG, not ERROR.
    CHECK(asked_too_early);
    CHECK(ms.count() < 1000);
    driver->set_connected(false);
}

// ---------------------------------------------------------------------------
// Waits and deadlines on a FakeTaskClock (issue #1386, decision 0005). Each
// case below drives one timed site of the camera driver with advance() and
// never sleeps for it. Declare the clock before the driver: it must outlive
// the driver and every body the driver joins.
// ---------------------------------------------------------------------------
namespace {

using alpacacore::test::FakeTaskClock;
using std::chrono::milliseconds;
using std::chrono::seconds;

// Holds one SDK call open until released, through FakeQHYSDK::before_call.
struct SdkGate {
    std::string fn;
    std::atomic<bool> armed{true};
    std::atomic<bool> entered{false};
    std::atomic<bool> release{false};

    void hold() {
        entered = true;
        // Bounded: a case that never releases fails its checks instead of hanging the job.
        const auto deadline = std::chrono::steady_clock::now() + seconds(30);
        while (!release.load() && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(milliseconds(1));
        }
    }

    void arm(FakeQHYSDK& fake, std::string call) {
        fn = std::move(call);
        fake.before_call = [this](const std::string& name) {
            if (armed.load() && name == fn) {
                hold();
            }
        };
    }
};

// Gate before the decorator lock so telemetry can park on the fake clock;
// its registered wait then distinguishes disconnect's reap from a poll wait.
struct CoolerReviewSDK : LockedQHYSDK {
    explicit CoolerReviewSDK(FakeQHYSDK& fake) : LockedQHYSDK(fake) {}
    SdkGate* temperature_gate = nullptr;
    SdkGate* telemetry_gate = nullptr;
    SdkGate* pwm_gate = nullptr;
    SdkGate* pwm_return_gate = nullptr;
    SdkGate* off_release_gate = nullptr;
    std::atomic<int> regulation_calls{0};
    std::atomic<int> pwm_off_writes{0};
    std::atomic<int> pwm_writes_at_close{-1};
    std::shared_ptr<std::atomic<bool>> off_running;
    std::atomic<int> pwm_attempts{0};
    std::atomic<int> throw_pwm{0};  // this many of the next PWM-zero writes fail
    int pwm_error = 0;              // with this ASCOM code; 0: with a nonstandard exception

    void close_camera(const std::string& id) override {
        pwm_writes_at_close = pwm_off_writes.load();
        LockedQHYSDK::close_camera(id);
    }

    void control_temp(const std::string& id, double target) override {
        ++regulation_calls;
        if (temperature_gate != nullptr) {
            temperature_gate->hold();
        }
        LockedQHYSDK::control_temp(id, target);
    }

    double get_param(const std::string& id, int control) override {
        const auto result = LockedQHYSDK::get_param(id, control);
        if (control == alpacacore::vendor::qhy::control::CURTEMP && telemetry_gate != nullptr &&
            telemetry_gate->armed.load())
            telemetry_gate->hold();
        return result;
    }

    void set_param(const std::string& id, int control, double value) override {
        LockedQHYSDK::set_param(id, control, value);
        if (control == alpacacore::vendor::qhy::control::MANULPWM && value == 0.0) {
            ++pwm_off_writes;
        }
    }

    std::function<void()> prepare_cooler_off(const std::string& id,
                                             std::shared_ptr<std::atomic<bool>> running) override {
        off_running = running;
        auto action = LockedQHYSDK::prepare_cooler_off(id, std::move(running));
        auto retained =
            std::shared_ptr<std::function<void()>>(new std::function<void()>(std::move(action)), [this](auto* p) {
                if (off_release_gate != nullptr) off_release_gate->hold();
                delete p;
            });
        return [this, retained = std::move(retained)] {
            if (pwm_gate != nullptr) pwm_gate->hold();
            ++pwm_attempts;
            if (throw_pwm.load() > 0) {
                --throw_pwm;
                if (pwm_error == 0) throw 7;
                throw alpacacore::AlpacaException("injected PWM-zero failure", pwm_error);
            }
            (*retained)();
            ++pwm_off_writes;
            if (pwm_return_gate != nullptr) pwm_return_gate->hold();
        };
    }
};

// Collects the QHY log lines of one case (workers log from their own threads).
struct QhyLogCapture {
    std::mutex mutex;
    std::vector<std::pair<alpacacore::logging::LogLevel, std::string>> lines;
    alpacacore::logging::LogSink previous_sink = alpacacore::logging::get_log_sink();

    QhyLogCapture() {
        alpacacore::logging::set_log_sink([this](auto level, auto component, auto message) {
            if (component == "QHY") {
                std::lock_guard<std::mutex> lock(mutex);
                lines.emplace_back(level, message);
            }
        });
    }
    ~QhyLogCapture() { alpacacore::logging::set_log_sink(previous_sink); }

    std::string find(const std::string& needle) {
        std::lock_guard<std::mutex> lock(mutex);
        for (const auto& [level, line] : lines) {
            if (line.find(needle) != std::string::npos) {
                return line;
            }
        }
        return {};
    }

    std::vector<alpacacore::logging::LogLevel> levels(const std::string& needle) {
        std::lock_guard<std::mutex> lock(mutex);
        std::vector<alpacacore::logging::LogLevel> result;
        for (const auto& [level, line] : lines) {
            if (line.find(needle) != std::string::npos) result.push_back(level);
        }
        return result;
    }
};

// Advances virtual time 20 ms at a time, in lock step with the woken threads,
// until `done` holds; returns the virtual time spent. This is what lets a
// reap loop (which sleeps 20 ms per pass on the clock) make progress. Each
// step also yields `pace` of real time: a worker that is about to finish needs
// real time to do so, and without it the loop would run a 2 s virtual bound (a
// slot body's reap, a start waiting for an exposure body) out in microseconds
// and give up on a body that was seconds from done.
// Not step_until() in driver_rig.h: that waits for every known thread to park on the clock, and these cases hold a
// worker in an SDK call, off the clock, while time moves.
milliseconds pump_until(FakeTaskClock& clock, const std::function<bool()>& done,
                        std::chrono::microseconds pace = std::chrono::milliseconds(2), int max_steps = 400) {
    milliseconds spent{0};
    for (int i = 0; i < max_steps && !done(); ++i) {
        clock.advance(milliseconds(20));
        spent += milliseconds(20);
        // Short bound: a poller woken by this step can block on the SDK lock a
        // wedged call holds, and would otherwise stall every step for the bound.
        clock.wait_for_woken_settled(milliseconds(2));
        std::this_thread::sleep_for(pace);
    }
    return spent;
}

// Steps virtual time in the background while it lives. Teardown on a failure
// path needs it: a failed REQUIRE unwinds into a driver destructor whose reap
// loops park on the fake clock, and nobody else would advance it.
class ClockPump {
public:
    explicit ClockPump(FakeTaskClock& clock)
        : thread_([this, &clock] {
              while (!stop_.load()) {
                  clock.advance(milliseconds(20));
                  std::this_thread::sleep_for(milliseconds(2));
              }
          }) {}
    ClockPump(const ClockPump&) = delete;
    ClockPump& operator=(const ClockPump&) = delete;
    ~ClockPump() {
        stop_ = true;
        thread_.join();
    }

private:
    std::atomic<bool> stop_{false};
    std::thread thread_;
};

// Declared after the driver (and any gate): on every exit path it opens the
// gate and destroys the driver while a ClockPump keeps virtual time moving.
struct TeardownGuard {
    FakeTaskClock& clock;
    std::unique_ptr<alpacacore::CameraDriver>& driver;
    SdkGate* gate = nullptr;
    WorkerStartGate* worker_gate = nullptr;
    SdkGate* other_gate = nullptr;
    ~TeardownGuard() {
        if (worker_gate != nullptr) {
            worker_gate->release();
        }
        if (gate != nullptr) {
            gate->release = true;
        }
        if (other_gate != nullptr) other_gate->release = true;
        ClockPump pump(clock);
        driver.reset();
    }
};

// Joins a helper thread on every exit path, opening the gate and pumping the
// clock first so the join cannot wait on a wedged call or a parked reap loop.
struct JoinPumped {
    FakeTaskClock& clock;
    std::thread& thread;
    SdkGate* gate = nullptr;
    WorkerStartGate* worker_gate = nullptr;
    ~JoinPumped() {
        if (worker_gate != nullptr) {
            worker_gate->release();
        }
        if (gate != nullptr) {
            gate->release = true;
        }
        ClockPump pump(clock);
        if (thread.joinable()) {
            thread.join();
        }
    }
};

// Disconnects on a helper thread and steps virtual time until it returns. A
// clean disconnect needs one or two steps; the 10 ms of real time per step
// gives a slot body that is still finishing about a second before the 2 s reap
// bound leaves it cancelled.
milliseconds disconnect_stepping(FakeTaskClock& clock, alpacacore::CameraDriver& driver) {
    std::atomic<bool> done{false};
    std::thread t([&] {
        driver.set_connected(false);
        done = true;
    });
    JoinPumped joiner{clock, t};
    return pump_until(clock, [&] { return done.load(); }, milliseconds(10));
}

// set_cooler_on(true) on a helper thread while virtual time steps. The ON path
// reaps the stopped PID worker with a sleep on the fake clock; a PID that exits
// just after the first running check leaves that sleep with nobody to wake it
// (the coverage-job hang, issue #1773). The steps are bounded, so a failure
// returns instead of hanging; the call's exception is rethrown here.
void cooler_on_stepping(FakeTaskClock& clock, alpacacore::CameraDriver& driver) {
    std::atomic<bool> done{false};
    std::exception_ptr error;
    std::thread t([&] {
        try {
            driver.set_cooler_on(true);
        } catch (...) {
            error = std::current_exception();
        }
        done = true;
    });
    {
        JoinPumped joiner{clock, t};
        pump_until(clock, [&] { return done.load(); }, milliseconds(10));
    }
    if (error) std::rethrow_exception(error);
}

// start_exposure on a helper thread while virtual time steps. A body publishes its frame and clears its in-SDK flag
// before the session counts it finished, so a start right after ImageReady or that flag can still find the session
// busy and wait for it on the fake clock; a start on the test thread would wait with nobody stepping it (the
// coverage-job hang, run 48936822282). The call's exception is rethrown here.
void start_stepping(FakeTaskClock& clock, alpacacore::CameraDriver& driver, double duration, bool light = true) {
    std::atomic<bool> done{false};
    std::exception_ptr error;
    std::thread t([&] {
        try {
            driver.start_exposure(duration, light);
        } catch (...) {
            error = std::current_exception();
        }
        done = true;
    });
    {
        JoinPumped joiner{clock, t};
        pump_until(clock, [&] { return done.load(); });
    }
    if (error) std::rethrow_exception(error);
}

// Disconnects a driver with a wedged worker: steps virtual time until the
// reap logs `reaped`, then releases the gate (the wedged SDK call holds the
// SDK lock, so the rest of the disconnect cannot finish before that) and steps
// until the disconnect returns. Returns the virtual time up to the reap.
milliseconds disconnect_reaping(FakeTaskClock& clock, alpacacore::CameraDriver& driver, QhyLogCapture& logs,
                                SdkGate& gate, const std::string& reaped) {
    const auto waits_before = clock.wait_count();
    std::atomic<bool> done{false};
    std::thread t([&] {
        driver.set_connected(false);
        done = true;
    });
    JoinPumped joiner{clock, t, &gate};
    // The reap loop registers a new wait on the clock; the pollers being
    // stopped only exit. A loop on the real clock registers none.
    REQUIRE(clock.wait_for_wait_count(waits_before + 1, seconds(2)));
    const auto spent = pump_until(clock, [&] { return !logs.find(reaped).empty(); });
    gate.release = true;
    pump_until(clock, [&] { return done.load(); });
    return spent;
}

int logged_ms(const std::string& line) {
    const auto at = line.find("after ");
    return at == std::string::npos ? -1 : std::stoi(line.substr(at + 6));
}

}  // namespace

TEST_CASE("QHY Camera Driver - exposure limits fail fast during connect", "[qhy][camera][unit][getter-stall]") {
    const bool maximum = GENERATE(false, true);
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    gate.arm(fake, "init_camera");
    auto driver = alpacacore::vendor::qhy::create_qhy_camera_by_index(0, 0, fake, clock);
    TeardownGuard teardown{clock, driver, &gate};
    driver->connect();
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    std::atomic<int> error{0};
    std::thread reader([&] {
        try {
            if (maximum)
                (void)driver->get_exposure_max();
            else
                (void)driver->get_exposure_min();
            error = -1;
        } catch (const alpacacore::AlpacaException& ex) {
            error = ex.error_code();
        }
    });
    JoinPumped joiner{clock, reader, &gate};
    CHECK(wait_until([&] { return error.load() != 0; }, milliseconds(500)));
    CHECK(error.load() == AlpacaError::NotConnected);
}

TEST_CASE("QHY Camera Driver - metadata is tied to worker arm not request or readout",
          "[qhy][camera][unit][taskclock][metadata]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    gate.arm(fake, "register_exposure_worker");
    auto hold_registration = fake.before_call;
    std::thread::id arm_thread, download_thread;
    std::chrono::system_clock::time_point arm_upper;
    fake.before_call = [&](const std::string& name) {
        hold_registration(name);
        if (name == "start_single_frame") {
            arm_thread = std::this_thread::get_id();
            arm_upper = std::chrono::system_clock::now();
        } else if (name == "get_single_frame") {
            download_thread = std::this_thread::get_id();
        }
    };
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    // The uncooled USB check waits on the clock too (#3897).
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, seconds(5)));
    std::thread starter([&] { driver->start_exposure(0.012345, true); });
    JoinPumped joiner{clock, starter, &gate};
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    alpacacore::test::require_last_exposure_unset(*driver);
    clock.advance(milliseconds(500));
    CHECK(driver->get_percent_completed() == 0.0);
    const auto arm_lower = std::chrono::system_clock::now();
    gate.release = true;
    starter.join();
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));  // mandatory post-arm settle
    alpacacore::test::require_last_exposure_unset(*driver);
    CHECK_FALSE(driver->get_image_ready());
    clock.advance(milliseconds(6));
    ALPACA_REQUIRE_APPROX(driver->get_percent_completed(), 100.0 * 0.006 / 0.012345);
    clock.advance(milliseconds(994));
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    CHECK(driver->get_last_exposure_duration() == 0.012345);
    const auto start = driver->get_last_exposure_start_time();
    CHECK(start >= arm_lower);
    CHECK(start <= arm_upper);
    CHECK(arm_thread == download_thread);
    CHECK(arm_thread != std::this_thread::get_id());
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

TEST_CASE("QHY Camera Driver - pending cancelled and timed out frames cannot publish metadata",
          "[qhy][camera][unit][taskclock][metadata]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    gate.arm(fake, "get_single_frame");
    gate.armed = false;
    auto hold_frame = fake.before_call;
    std::atomic<bool> cancelled{false};
    fake.before_call = [&](const std::string& name) {
        hold_frame(name);
        if (name == "cancel_exposure") cancelled = true;
    };
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    const auto not_connected = [&] {
        CHECK(error_code_of([&] { (void)driver->get_last_exposure_duration(); }) == AlpacaError::NotConnected);
        CHECK(error_code_of([&] { (void)driver->get_last_exposure_start_time(); }) == AlpacaError::NotConnected);
    };
    not_connected();
    driver->set_connected(true);
    alpacacore::test::require_last_exposure_unset(*driver);
    const bool previous_success = GENERATE(false, true);
    std::chrono::system_clock::time_point previous_start{};
    if (previous_success) {
        driver->start_exposure(0.02, true);
        REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
        REQUIRE_NOTHROW(previous_start = driver->get_last_exposure_start_time());
        driver->set_connected(true);  // redundant connect keeps the pair
    }
    const auto unchanged = [&] {
        if (previous_success) {
            CHECK(driver->get_last_exposure_duration() == 0.02);
            CHECK(driver->get_last_exposure_start_time() == previous_start);
        } else {
            alpacacore::test::require_last_exposure_unset(*driver);
        }
    };
    gate.armed = true;
    start_stepping(clock, *driver, 2.0);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    unchanged();
    CHECK_FALSE(driver->get_image_ready());
    CHECK(error_code_of([&] { driver->start_exposure(-1.0, true); }) == AlpacaError::InvalidValue);
    unchanged();
    SECTION("abort rejects even a late successful SDK frame") {
        cancelled = false;
        std::atomic<bool> abort_done{false};
        std::thread aborter([&] {
            driver->abort_exposure();
            abort_done = true;
        });
        JoinPumped joiner{clock, aborter, &gate};
        REQUIRE(wait_until([&] { return cancelled.load(); }));
        gate.release = true;
        // Step the clock until the aborter returns (AbortExposure does not join the body since #3332).
        pump_until(clock, [&] { return abort_done.load(); });
        REQUIRE(abort_done.load());
        aborter.join();
        CHECK_FALSE(driver->get_image_ready());
    }
    SECTION("watchdog rejects even a late successful SDK frame") {
        clock.advance(seconds(62));
        CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == AlpacaError::DriverException);
        gate.release = true;
    }
    SECTION("download failure preserves the pair") {
        fake.frame_ok = false;
        gate.release = true;
        // The body asks the camera list again for a second on this clock before it fails (#3591).
        REQUIRE(clock.drain_until(
            [&] { return error_code_of([&] { (void)driver->get_image_ready(); }) == AlpacaError::DriverException; },
            milliseconds(250), seconds(5)));
    }
    SECTION("a new success replaces both values") {
        gate.release = true;
        REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
        CHECK(driver->get_last_exposure_duration() == 2.0);
        CHECK(driver->get_last_exposure_start_time() >= previous_start);
        CHECK(disconnect_stepping(clock, *driver) < seconds(2));
        not_connected();
        driver->set_connected(true);
        alpacacore::test::require_last_exposure_unset(*driver);
        return;
    }
    unchanged();
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
    not_connected();
    driver->set_connected(true);
    alpacacore::test::require_last_exposure_unset(*driver);
}

namespace {

// Model the real wrapper's nested InitQHYCCD, which the ordinary fake omits.
struct ModeSDK : FakeQHYSDK {
    explicit ModeSDK(bool cooled = false)
        : FakeQHYSDK(cooled ? FakeQHYSDK::with_one_cooled_camera() : FakeQHYSDK::with_one_camera()) {}
    void set_readout_mode(const std::string& id, uint32_t mode) override {
        FakeQHYSDK::set_readout_mode(id, mode);
        init_camera(id);
    }
};

// Unlike LockedQHYSDK, production close drops a map reference without waiting
// for the physical call mutex. Keep the fake open until the held calls finish.
struct RetainedTemperatureSDK : LockedQHYSDK {
    explicit RetainedTemperatureSDK(FakeQHYSDK& fake) : LockedQHYSDK(fake) {}
    bool defer_close = false;
    std::atomic<bool> close_observed{false};
    std::atomic<bool> temperature_returned{false};

    void close_camera(const std::string& id) override {
        if (defer_close) {
            close_observed = true;
        } else {
            LockedQHYSDK::close_camera(id);
        }
    }
    void control_temp(const std::string& id, double target) override {
        LockedQHYSDK::control_temp(id, target);
        temperature_returned = true;
    }
    bool is_control_available(const std::string& id, int control_id) override {
        // Keep telemetry out of the held physical-call queue.
        if (control_id == alpacacore::vendor::qhy::control::CURTEMP) return false;
        return LockedQHYSDK::is_control_available(id, control_id);
    }
};

// Observes the exposure body's "inside the SDK" flag (QHYSDK::register_exposure_worker). With defer_close, a close
// does not wait for the decorator lock that a held frame call keeps (production close drops a map reference without
// waiting for the physical call mutex), so a case can tell a joined body from one left running.
struct ExposureObservedSDK : LockedQHYSDK {
    explicit ExposureObservedSDK(FakeQHYSDK& fake) : LockedQHYSDK(fake) {}
    std::shared_ptr<std::atomic<bool>> running;
    bool defer_close = false;
    std::atomic<bool> close_observed{false};

    void register_exposure_worker(const std::string& id, std::shared_ptr<std::atomic<bool>> flag) override {
        running = flag;
        LockedQHYSDK::register_exposure_worker(id, std::move(flag));
    }
    void close_camera(const std::string& id) override {
        if (defer_close) {
            close_observed = true;
        } else {
            LockedQHYSDK::close_camera(id);
        }
    }
};

// A frame call held until the driver cancels the SDK exposure, which then takes `linger` more to return, so a
// caller that does not join the body returns while the body is still inside the SDK.
void hold_frame_until_cancel(FakeQHYSDK& fake, SdkGate& gate, std::atomic<int>& cancels_while_held,
                             milliseconds linger = milliseconds(200)) {
    fake.before_call = [&gate, &cancels_while_held, linger](const std::string& fn) {
        if (fn == "get_single_frame") {
            gate.hold();
            std::this_thread::sleep_for(linger);
        } else if (fn == "cancel_exposure") {
            if (gate.entered.load() && !gate.release.load()) ++cancels_while_held;
            gate.release = true;
        }
    };
}

int read_cached_control(alpacacore::CameraDriver& driver, const std::string& property) {
    if (property == "Gain")
        return driver.get_gain();
    else if (property == "Offset")
        return driver.get_offset();
    else if (property == "GainMin")
        return driver.get_gain_min();
    else if (property == "GainMax")
        return driver.get_gain_max();
    else if (property == "OffsetMin")
        return driver.get_offset_min();
    else if (property == "OffsetMax")
        return driver.get_offset_max();
    else if (property == "MaxBinX")
        return driver.get_max_bin_x();
    else
        return driver.get_max_bin_y();
}

TEST_CASE("QHY Camera Driver - control getters finish while a download is blocked",
          "[qhy][camera][unit][control-cache]") {
    const std::string property =
        GENERATE("Gain", "Offset", "GainMin", "GainMax", "OffsetMin", "OffsetMax", "MaxBinX", "MaxBinY");
    CAPTURE(property);
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    gate.arm(fake, "get_single_frame");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver, &gate};
    driver->set_connected(true);
    const int expected = read_cached_control(*driver, property);
    driver->start_exposure(0.02, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    const auto reads =
        fake.call_count("get_param") + fake.call_count("get_param_range") + fake.call_count("is_control_available");
    int actual = -1;
    std::atomic<bool> done{false};
    std::thread reader([&] {
        actual = read_cached_control(*driver, property);
        done = true;
    });
    JoinPumped joiner{clock, reader, &gate};
    CHECK(wait_until([&] { return done.load(); }, milliseconds(500)));
    CHECK_FALSE(gate.release.load());
    gate.release = true;
    reader.join();
    CHECK(actual == expected);
    CHECK(fake.call_count("get_param") + fake.call_count("get_param_range") + fake.call_count("is_control_available") ==
          reads);
}

TEST_CASE("QHY Camera Driver - control caches follow applied mode values rather than ignored writes",
          "[qhy][camera][unit][control-cache]") {
    using namespace alpacacore::vendor::qhy;
    struct HdrSDK : FakeQHYSDK {
        HdrSDK() : FakeQHYSDK(FakeQHYSDK::with_one_camera()) {}
        bool hdr = false;
        void set_readout_mode(const std::string& id, uint32_t mode) override {
            FakeQHYSDK::set_readout_mode(id, mode);
            hdr = mode == 1;
            params[control::GAIN] = 9;
            params[control::OFFSET] = 100;
            param_ranges[control::GAIN].max = hdr ? 90 : 100;
            param_ranges[control::OFFSET].max = hdr ? 200 : 255;
            if (hdr)
                controls_available.insert(control::BIN4X4);
            else
                controls_available.erase(control::BIN4X4);
        }
        void set_param(const std::string& id, int control_id, double value) override {
            if (hdr && (control_id == control::GAIN || control_id == control::OFFSET)) return;
            FakeQHYSDK::set_param(id, control_id, value);
        }
    } fake;
    LockedQHYSDK sdk(fake);
    auto driver = create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->set_gain(42);
    driver->set_offset(17);
    driver->set_readout_mode(1);
    CHECK(driver->get_gain() == 9);
    CHECK(driver->get_offset() == 100);
    CHECK(driver->get_gain_max() == 90);
    CHECK(driver->get_offset_max() == 200);
    CHECK(driver->get_max_bin_x() == 4);
    CHECK(driver->get_max_bin_y() == 4);
    driver->set_gain(43);
    driver->set_offset(18);
    CHECK(driver->get_gain() == 9);
    CHECK(driver->get_offset() == 100);
    driver->set_readout_mode(0);
    CHECK(driver->get_gain() == 43);
    CHECK(driver->get_offset() == 18);
    CHECK(driver->get_gain_max() == 100);
    CHECK(driver->get_offset_max() == 255);
    CHECK(driver->get_max_bin_x() == 2);
}

TEST_CASE("QHY Camera Driver - failed control writes never leave a trusted old value",
          "[qhy][camera][unit][control-cache]") {
    const bool gain = GENERATE(false, true);
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    fake.throw_from.insert("set_param");
    require_alpaca_error([&] { gain ? driver->set_gain(42) : driver->set_offset(17); },
                         alpacacore::AlpacaError::DriverException);
    // The failed write cleared the cached value, so the read reports the empty cache.
    require_alpaca_error([&] { (void)(gain ? driver->get_gain() : driver->get_offset()); },
                         alpacacore::AlpacaError::InvalidOperation);
    fake.throw_from.clear();
    if (gain)
        driver->set_gain(43);
    else
        driver->set_offset(18);
    CHECK((gain ? driver->get_gain() : driver->get_offset()) == (gain ? 43 : 18));
}

void check_cached_getters_during_mode_change(const std::string& blocked_call) {
    const std::string property =
        GENERATE("Name", "CameraXSize", "CameraYSize", "PixelSizeX", "PixelSizeY", "ReadoutModes", "CameraState",
                 "ImageReady", "LastExposureDuration", "LastExposureStartTime", "ExposureMin", "ExposureMax");
    CAPTURE(blocked_call, property);
    FakeTaskClock clock;
    SdkGate gate;
    ModeSDK fake;
    fake.read_directly = true;
    gate.arm(fake, blocked_call);
    gate.armed = false;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver, &gate};
    driver->set_connected(true);
    driver->start_exposure(0.02, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    const auto name = driver->get_name();
    const auto width = driver->get_camera_x_size();
    const auto height = driver->get_camera_y_size();
    const auto pixel_x = driver->get_pixel_size_x();
    const auto pixel_y = driver->get_pixel_size_y();
    const auto modes = driver->get_readout_modes();
    const auto state = driver->get_camera_state();
    const auto start = driver->get_last_exposure_start_time();
    fake.param_ranges[alpacacore::vendor::qhy::control::EXPOSURE].max = 3'000'000.0;
    gate.armed = true;
    int mode_error = -1;
    std::thread changer([&] { mode_error = worker_code_of([&] { driver->set_readout_mode(1); }); });
    JoinPumped change_joiner{clock, changer, &gate};
    REQUIRE(wait_until([&] { return gate.entered.load(); }));

    std::atomic<bool> done{false};
    bool matches = false;
    int read_error = -1;
    std::thread reader([&] {
        read_error = worker_code_of([&] {
            if (property == "Name")
                matches = driver->get_name() == name;
            else if (property == "CameraXSize")
                matches = driver->get_camera_x_size() == width;
            else if (property == "CameraYSize")
                matches = driver->get_camera_y_size() == height;
            else if (property == "PixelSizeX")
                matches = driver->get_pixel_size_x() == pixel_x;
            else if (property == "PixelSizeY")
                matches = driver->get_pixel_size_y() == pixel_y;
            else if (property == "ReadoutModes")
                matches = driver->get_readout_modes() == modes;
            else if (property == "CameraState")
                matches = driver->get_camera_state() == state;
            else if (property == "ImageReady")
                matches = driver->get_image_ready();
            else if (property == "LastExposureDuration")
                matches = driver->get_last_exposure_duration() == 0.02;
            else if (property == "LastExposureStartTime")
                matches = driver->get_last_exposure_start_time() == start;
            else if (property == "ExposureMin")
                (void)driver->get_exposure_min();
            else
                (void)driver->get_exposure_max();
        });
        done = true;
    });
    JoinPumped read_joiner{clock, reader, &gate};
    const bool completed_while_blocked = wait_until([&] { return done.load(); }, milliseconds(500));
    CHECK_FALSE(gate.release.load());
    gate.release = true;
    reader.join();
    changer.join();
    CHECK(completed_while_blocked);
    if (property == "ExposureMin" || property == "ExposureMax") {
        CHECK(read_error == AlpacaError::DriverException);
    } else {
        CHECK(read_error == 0);
        CHECK(matches);
    }
    CHECK(mode_error == 0);
    CHECK(driver->get_exposure_max() == 3.0);
}

void check_failed_qhy_mode_configuration(bool fail_reinitialization) {
    ModeSDK fake;
    FakeTaskClock clock;
    fake.read_directly = true;
    fake.param_ranges[alpacacore::vendor::qhy::control::EXPOSURE].max = 5'000'000.0;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver};
    driver->set_connected(true);
    REQUIRE(driver->get_exposure_max() == 5.0);
    fake.param_ranges[alpacacore::vendor::qhy::control::EXPOSURE].max = 3'000'000.0;
    const bool range_returns_failure = !fail_reinitialization && GENERATE(false, true);
    if (range_returns_failure) {
        fake.param_ranges[alpacacore::vendor::qhy::control::EXPOSURE].available = false;
    } else {
        fake.throw_from.insert(fail_reinitialization ? "init_camera" : "get_param_range");
    }
    const int mode_writes = fake.call_count("set_readout_mode");
    const int initializations = fake.call_count("init_camera");
    CHECK(error_code_of([&] { driver->set_readout_mode(1); }) == AlpacaError::DriverException);
    CHECK(fake.call_count("set_readout_mode") == mode_writes + 1);
    CHECK(fake.call_count("init_camera") == initializations + 1);
    CHECK(fake.call_count("get_param_range") == (fail_reinitialization ? 3 : 4));
    CHECK(driver->get_connected());
    for (const auto& property :
         {"Gain", "Offset", "GainMin", "GainMax", "OffsetMin", "OffsetMax", "MaxBinX", "MaxBinY"}) {
        CHECK_THROWS_AS(read_cached_control(*driver, property), alpacacore::AlpacaException);
    }
    const int cancellations = fake.call_count("cancel_exposure");
    const int arms = fake.call_count("start_single_frame");
    CHECK(error_code_of([&] { (void)driver->get_exposure_max(); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { (void)driver->get_exposure_min(); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { driver->start_exposure(1.0, true); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { driver->start_exposure(-1.0, true); }) == AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { driver->set_readout_mode(-1); }) == AlpacaError::InvalidValue);
    CHECK(fake.call_count("cancel_exposure") == cancellations);
    CHECK(fake.call_count("start_single_frame") == arms);
    alpacacore::test::require_last_exposure_unset(*driver);
    // Removing injection alone must not make the old cached limits authoritative again.
    fake.throw_from.clear();
    fake.param_ranges[alpacacore::vendor::qhy::control::EXPOSURE].available = true;
    CHECK(error_code_of([&] { (void)driver->get_exposure_max(); }) == AlpacaError::DriverException);
    if (GENERATE(false, true)) {
        CHECK(disconnect_stepping(clock, *driver) < seconds(2));
        driver->set_connected(true);
    } else {
        driver->set_readout_mode(1);
    }
    CHECK(driver->get_exposure_max() == 3.0);
    CHECK(driver->get_exposure_min() == 0.0001);
    CHECK(driver->get_gain() == 10);
    CHECK(driver->get_offset() == 20);
    CHECK(driver->get_max_bin_x() == 2);
    driver->start_exposure(1.0, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    CHECK(driver->get_last_exposure_duration() == 1.0);
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

}  // namespace

TEST_CASE("QHY Camera Driver - cached getters do not wait behind nested mode initialization",
          "[qhy][camera][unit][getter-stall]") {
    check_cached_getters_during_mode_change("init_camera");
}

TEST_CASE("QHY Camera Driver - cached getters do not wait behind mode range refresh",
          "[qhy][camera][unit][getter-stall]") {
    check_cached_getters_during_mode_change("get_param_range");
}

TEST_CASE("QHY Camera Driver - cached getters do not wait behind configuration writes",
          "[qhy][camera][unit][getter-stall]") {
    const std::string setter = GENERATE("Gain", "Offset", "BinX", "BinY");
    CAPTURE(setter);
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    gate.arm(fake, setter == "Gain" || setter == "Offset" ? "set_param" : "set_bin_mode");
    gate.armed = false;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver, &gate};
    driver->set_connected(true);
    const auto name = driver->get_name();
    gate.armed = true;
    int write_error = -1;
    std::thread writer([&] {
        write_error = worker_code_of([&] {
            if (setter == "Gain")
                driver->set_gain(42);
            else if (setter == "Offset")
                driver->set_offset(17);
            else if (setter == "BinX")
                driver->set_bin_x(2);
            else
                driver->set_bin_y(2);
        });
    });
    JoinPumped write_joiner{clock, writer, &gate};
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    std::atomic<bool> done{false};
    bool matches = false;
    int read_error = -1;
    std::thread reader([&] {
        read_error = worker_code_of([&] {
            matches = driver->get_name() == name && driver->get_camera_state() == alpacacore::CameraState::Idle &&
                      !driver->get_image_ready() && driver->get_exposure_max() == 3600.0;
        });
        done = true;
    });
    JoinPumped read_joiner{clock, reader, &gate};
    const bool completed_while_blocked = wait_until([&] { return done.load(); }, milliseconds(500));
    gate.release = true;
    reader.join();
    writer.join();
    CHECK(completed_while_blocked);
    CHECK(read_error == 0);
    CHECK(matches);
    CHECK(write_error == 0);
}

TEST_CASE("QHY Camera Driver - redundant connect does not wait behind configuration I/O",
          "[qhy][camera][unit][getter-stall]") {
    // Falsified by moving the connected/pending gate below the lifecycle/I/O locks.
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    gate.arm(fake, "set_param");
    gate.armed = false;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver, &gate};
    driver->set_connected(true);
    gate.armed = true;
    int write_error = -1;
    std::thread writer([&] { write_error = worker_code_of([&] { driver->set_gain(42); }); });
    JoinPumped write_joiner{clock, writer, &gate};
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    std::atomic<bool> done{false};
    int connect_error = -1;
    std::thread connector([&] {
        connect_error = worker_code_of([&] { driver->set_connected(true); });
        done = true;
    });
    JoinPumped connect_joiner{clock, connector, &gate};
    const bool completed_while_blocked = wait_until([&] { return done.load(); }, milliseconds(500));
    CHECK_FALSE(gate.release.load());
    gate.release = true;
    connector.join();
    writer.join();
    CHECK(completed_while_blocked);
    CHECK(connect_error == 0);
    CHECK(write_error == 0);
}

TEST_CASE("QHY Camera Driver - Disconnect records that a queued Connect has not opened the camera",
          "[qhy][camera][unit]") {
    alpacacore::test::Latch connect_entry;
    std::atomic<bool> recorded_disconnected{false};
    alpacacore::test::CaseLogSink hold_connect(
        alpacacore::logging::LogLevel::Trace, [&](auto, std::string_view message) {
            if (message == "run_connection_task: entry connect=true") {
                connect_entry.block();
            }
            if (message == "record_disconnect_if_connect_in_flight: recording, connected_now=false") {
                recorded_disconnected.store(true);
            }
        });
    auto fake = make_fake();
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", fake);
    driver->connect();
    REQUIRE(connect_entry.wait_entered());
    driver->set_connected(false);
    connect_entry.release();

    CHECK(recorded_disconnected.load());
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("open_camera") == 0);
}

TEST_CASE("QHY Camera Driver - a disconnected exposure does not validate against the old duration range",
          "[qhy][camera][unit]") {
    const bool failed_reconnect = GENERATE(false, true);
    CAPTURE(failed_reconnect);
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    const double too_long = driver->get_exposure_max() + 1.0;

    auto* state_lock = camera_state_lock(*driver);
    REQUIRE(state_lock != nullptr);
    alpacacore::test::Latch before_validation;
    auto exposure = std::async(std::launch::async, [&] {
        QhyMutexWatch watch(state_lock, &before_validation);
        return worker_code_of([&] { driver->start_exposure(too_long, true); });
    });
    REQUIRE(before_validation.wait_entered());

    driver->set_connected(false);
    if (failed_reconnect) {
        fake.throw_from.insert("open_camera");
        CHECK_THROWS(driver->set_connected(true));
    }
    before_validation.release();

    CHECK(exposure.get() == AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("start_single_frame") == 0);
}

TEST_CASE("QHY Camera Driver - cached control reads do not extend disconnect past a stuck temperature worker",
          "[qhy][camera][unit][getter-stall]") {
    const std::string property =
        GENERATE("Gain", "Offset", "GainMin", "GainMax", "OffsetMin", "OffsetMax", "MaxBinX", "MaxBinY");
    CAPTURE(property);
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    gate.arm(fake, "control_temp");
    RetainedTemperatureSDK sdk(fake);
    sdk.defer_close = true;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver, &gate};
    driver->set_connected(true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    std::atomic<bool> read_done{false};
    int read_error = -1;
    std::thread reader([&] {
        read_error = worker_code_of([&] { read_cached_control(*driver, property); });
        read_done = true;
    });
    JoinPumped read_joiner{clock, reader, &gate};
    CHECK(wait_until([&] { return read_done.load(); }));
    std::atomic<bool> done{false};
    int disconnect_error = -1;
    std::thread disconnector([&] {
        disconnect_error = worker_code_of([&] { driver->set_connected(false); });
        done = true;
    });
    JoinPumped disconnect_joiner{clock, disconnector, &gate};
    pump_until(clock, [&] { return done.load(); });
    const bool completed_while_blocked = done.load();
    const bool closed_while_blocked = sdk.close_observed.load();
    const bool disconnected_while_blocked = !driver->get_connected();
    CHECK_FALSE(gate.release.load());
    gate.release = true;
    {
        ClockPump pump(clock);
        reader.join();
        disconnector.join();
    }
    REQUIRE(wait_until([&] { return sdk.temperature_returned.load(); }));
    // Release the simulated last physical-handle reference only after the
    // calls finish; no fake bookkeeping is mutated underneath a blocked call.
    sdk.LockedQHYSDK::close_camera("fake-qhy-0");
    CHECK(completed_while_blocked);
    CHECK(closed_while_blocked);
    CHECK(disconnected_while_blocked);
    CHECK(disconnect_error == 0);
    CHECK(read_error == 0);
    CHECK(fake.ref_count("fake-qhy-0") == 0);
}

TEST_CASE("QHY Camera Driver - control caches refresh on reconnect", "[qhy][camera][unit][control-cache]") {
    using namespace alpacacore::vendor::qhy;
    const std::string property =
        GENERATE("Gain", "Offset", "GainMin", "GainMax", "OffsetMin", "OffsetMax", "MaxBinX", "MaxBinY");
    CAPTURE(property);
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    const auto previous = read_cached_control(*driver, property);
    driver->set_connected(false);
    CHECK(error_code_of([&] { read_cached_control(*driver, property); }) == AlpacaError::NotConnected);
    fake.params[control::GAIN] = 30;
    fake.params[control::OFFSET] = 40;
    fake.param_ranges[control::GAIN] = {3, 70, 1, true};
    fake.param_ranges[control::OFFSET] = {4, 80, 1, true};
    fake.controls_available.insert(control::BIN4X4);
    driver->set_connected(true);
    CHECK(read_cached_control(*driver, property) != previous);
}

// Falsified by: retaining the explicitly set gain or offset across disconnect.
TEST_CASE("QHY Camera Driver - readout changes do not restore gain or offset from a previous connection",
          "[qhy][camera][unit][control-cache]") {
    using namespace alpacacore::vendor::qhy;
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->set_gain(30);
    driver->set_offset(40);
    driver->set_connected(false);

    fake.params[control::GAIN] = 10;
    fake.params[control::OFFSET] = 20;
    driver->set_connected(true);
    const auto writes_before_mode_change = fake.call_count("set_param");
    driver->set_readout_mode(1);

    CHECK(driver->get_readout_mode() == 1);
    CHECK(fake.call_count("set_param") == writes_before_mode_change);
    CHECK(driver->get_gain() == 10);
    CHECK(driver->get_offset() == 20);
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - disconnect clears state before waiting for configuration I/O",
          "[qhy][camera][unit][getter-stall]") {
    // Falsified by taking disconnect's io_mutex_ before clearing connected_.
    const std::string setter = GENERATE("Gain", "Offset", "BinX", "BinY", "ReadoutMode");
    CAPTURE(setter);
    FakeTaskClock clock;
    SdkGate gate;
    ModeSDK fake;
    gate.arm(fake, setter == "ReadoutMode" ? "init_camera"
                                           : (setter == "BinX" || setter == "BinY" ? "set_bin_mode" : "set_param"));
    gate.armed = false;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver, &gate};
    driver->set_connected(true);
    gate.armed = true;
    int write_error = -1;
    std::thread writer([&] {
        write_error = worker_code_of([&] {
            if (setter == "Gain")
                driver->set_gain(42);
            else if (setter == "Offset")
                driver->set_offset(17);
            else if (setter == "BinX")
                driver->set_bin_x(2);
            else if (setter == "BinY")
                driver->set_bin_y(2);
            else
                driver->set_readout_mode(1);
        });
    });
    JoinPumped write_joiner{clock, writer, &gate};
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    std::atomic<bool> done{false};
    int disconnect_error = -1;
    std::thread disconnector([&] {
        disconnect_error = worker_code_of([&] { driver->set_connected(false); });
        done = true;
    });
    JoinPumped disconnect_joiner{clock, disconnector, &gate};
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, milliseconds(500)));
    CHECK(error_code_of([&] { driver->set_readout_mode(0); }) == AlpacaError::NotConnected);
    CHECK(error_code_of([&] { (void)driver->get_camera_x_size(); }) == AlpacaError::NotConnected);
    // StartExposure must refuse before queuing behind the writer's I/O lock.
    int start_error = -1;
    std::atomic<bool> start_done{false};
    std::thread starter([&] {
        start_error = worker_code_of([&] { driver->start_exposure(0.1, true); });
        start_done = true;
    });
    JoinPumped start_joiner{clock, starter, &gate};
    CHECK(wait_until([&] { return start_done.load(); }, milliseconds(500)));
    CHECK_FALSE(done.load());
    CHECK_FALSE(gate.release.load());
    gate.release = true;
    starter.join();
    writer.join();
    disconnector.join();
    CHECK(start_error == AlpacaError::NotConnected);
    CHECK(write_error == AlpacaError::NotConnected);
    CHECK(disconnect_error == 0);
}

TEST_CASE("QHY Camera Driver - configuration publication refuses a pending disconnect",
          "[qhy][camera][unit][disconnect-publication]") {
    const std::string setter = GENERATE("Gain", "Offset", "ReadoutMode");
    CAPTURE(setter);
    FakeTaskClock clock;
    SdkGate pid_gate;
    SdkGate write_gate;
    ModeSDK fake(true);
    write_gate.arm(fake, setter == "ReadoutMode" ? "init_camera" : "set_param");
    write_gate.armed = false;
    CoolerReviewSDK sdk(fake);
    sdk.temperature_gate = &pid_gate;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver, &pid_gate};
    driver->set_connected(true);
    REQUIRE(wait_until([&] { return pid_gate.entered.load(); }));
    REQUIRE(clock.wait_for_waiters(1, seconds(2)));
    write_gate.armed = true;
    int write_error = -1;
    std::thread writer([&] {
        write_error = worker_code_of([&] {
            if (setter == "Gain")
                driver->set_gain(42);
            else if (setter == "Offset")
                driver->set_offset(17);
            else
                driver->set_readout_mode(1);
        });
    });
    JoinPumped write_joiner{clock, writer, &write_gate};
    REQUIRE(wait_until([&] { return write_gate.entered.load(); }));
    const auto waits = clock.wait_count();
    std::thread disconnector([&] { driver->set_connected(false); });
    JoinPumped disconnect_joiner{clock, disconnector, &write_gate};
    REQUIRE(clock.wait_for_wait_count(waits + 1, seconds(2)));  // Disconnect is reaping the held PID.
    REQUIRE(driver->get_connected());
    write_gate.release = true;
    writer.join();
    CHECK(write_error == AlpacaError::NotConnected);
    CHECK(driver->get_readout_mode() == 0);
    if (setter == "ReadoutMode") {
        CHECK(error_code_of([&] { (void)driver->get_exposure_max(); }) == AlpacaError::DriverException);
    }
    pid_gate.release = true;
    ClockPump pump(clock);
    disconnector.join();
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("QHY Camera Driver - pulse guide returns while a readout mode transaction holds I/O",
          "[qhy][camera][unit][pulse-review]") {
    const std::string blocked_call = GENERATE("init_camera", "get_param_range");
    CAPTURE(blocked_call);
    struct ObservedSDK : LockedQHYSDK {
        explicit ObservedSDK(FakeQHYSDK& fake) : LockedQHYSDK(fake) {}
        std::shared_ptr<std::atomic<bool>> guide_finished = std::make_shared<std::atomic<bool>>(false);
        bool guide(const std::string& id, uint32_t direction, uint16_t duration,
                   const alpacacore::vendor::qhy::StillWanted& still_wanted) override {
            struct Finish {
                std::shared_ptr<std::atomic<bool>> done;
                ~Finish() {
                    done->store(true);
                    done->notify_all();
                }
            } finish{guide_finished};
            return LockedQHYSDK::guide(id, direction, duration, still_wanted);
        }
    };
    FakeTaskClock clock;
    SdkGate gate;
    ModeSDK fake;
    gate.arm(fake, blocked_call);
    gate.armed = false;
    ObservedSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver, &gate};
    driver->set_connected(true);
    REQUIRE(sdk.is_control_available("fake-qhy-0", alpacacore::vendor::qhy::control::ST4PORT));
    REQUIRE(driver->get_can_pulse_guide());
    gate.armed = true;
    int mode_error = -1;
    std::thread changer([&] { mode_error = worker_code_of([&] { driver->set_readout_mode(1); }); });
    JoinPumped change_joiner{clock, changer, &gate};
    REQUIRE(wait_until([&] { return gate.entered.load(); }));

    std::atomic<bool> returned{false};
    int pulse_error = -1;
    std::thread guider([&] {
        pulse_error = worker_code_of([&] { driver->pulse_guide(0, 500); });
        returned = true;
    });
    JoinPumped guide_joiner{clock, guider, &gate};
    // The guide body runs in pulse_slot_, which only the destructor joins; a disconnect does not wait for it.
    struct GuideDrain {
        SdkGate& gate;
        std::thread& caller;
        int& error;
        std::shared_ptr<std::atomic<bool>> finished;
        ~GuideDrain() {
            gate.release = true;
            if (caller.joinable()) {
                caller.join();
            }
            if (error == 0) {
                finished->wait(false);
            }
        }
    } drain{gate, guider, pulse_error, sdk.guide_finished};

    const bool returned_while_blocked = wait_until([&] { return returned.load(); }, milliseconds(500));
    CHECK_FALSE(gate.release.load());
    REQUIRE(returned_while_blocked);
    CHECK(pulse_error == 0);
    CHECK(driver->get_is_pulse_guiding());
    CHECK_FALSE(sdk.guide_finished->load());

    gate.release = true;
    guider.join();
    changer.join();
    if (pulse_error == 0) {
        sdk.guide_finished->wait(false);
    }
    CHECK(mode_error == 0);
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

TEST_CASE("QHY Camera Driver - mode transactions serialize exposure setup and reconnect",
          "[qhy][camera][unit][getter-stall][mode-review]") {
    const std::string blocked_call = GENERATE("init_camera", "get_param_range");
    const bool reconnect = GENERATE(false, true);
    const bool completed_exposure = GENERATE(false, true);
    CAPTURE(blocked_call, reconnect, completed_exposure);
    struct ObservedSDK : LockedQHYSDK {
        ObservedSDK(alpacacore::vendor::qhy::QHYSDK& inner, SdkGate& gate) : LockedQHYSDK(inner), gate(gate) {}
        SdkGate& gate;
        std::atomic<bool> exposure_setup{false};
        std::atomic<bool> closed{false};
        std::atomic<bool> cancelled{false};
        std::promise<void> first_body_ended;
        std::once_flag first_frame;
        // Runs on the exposure body's thread.
        bool get_single_frame(const std::string& id, uint8_t* buffer, uint32_t& width, uint32_t& height, uint32_t& bpp,
                              uint32_t& channels, const alpacacore::vendor::qhy::StillWanted& still_wanted) override {
            std::call_once(first_frame, [this] { first_body_ended.set_value_at_thread_exit(); });
            return LockedQHYSDK::get_single_frame(id, buffer, width, height, bpp, channels, still_wanted);
        }
        void cancel_exposure(const std::string& id) override {
            if (gate.entered.load() && !gate.release.load()) cancelled = true;
            LockedQHYSDK::cancel_exposure(id);
        }
        void set_param(const std::string& id, int control_id, double value) override {
            if (gate.entered.load() && !gate.release.load() && control_id == alpacacore::vendor::qhy::control::EXPOSURE)
                exposure_setup = true;
            LockedQHYSDK::set_param(id, control_id, value);
        }
        void close_camera(const std::string& id) override {
            if (gate.entered.load() && !gate.release.load()) closed = true;
            LockedQHYSDK::close_camera(id);
        }
    };
    FakeTaskClock clock;
    SdkGate gate;
    ModeSDK fake;
    fake.read_directly = true;
    gate.arm(fake, blocked_call);
    gate.armed = false;
    ObservedSDK sdk(fake, gate);
    const std::future<void> first_body_ended = sdk.first_body_ended.get_future();
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver, &gate};
    driver->set_connected(true);
    if (completed_exposure) {
        driver->start_exposure(0.02, true);
        // The body's thread exits after CaptureSession counts the body finished, unlike the in-SDK flag, which clears
        // while the session is still busy (#3576).
        REQUIRE(first_body_ended.wait_for(seconds(20)) == std::future_status::ready);
        REQUIRE(driver->get_image_ready());
    }
    gate.armed = true;
    int mode_error = -1;
    std::thread changer([&] { mode_error = worker_code_of([&] { driver->set_readout_mode(1); }); });
    JoinPumped change_joiner{clock, changer, &gate};
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    std::atomic<bool> started{false};
    std::atomic<bool> done{false};
    int competing_error = -1;
    std::string competing_message;
    std::thread competitor([&] {
        started = true;
        competing_error = worker_code_of([&] {
            if (reconnect) {
                driver->set_connected(false);
                driver->set_connected(true);
            } else {
                try {
                    driver->start_exposure(0.02, true);
                } catch (const alpacacore::AlpacaException& ex) {
                    competing_message = ex.what();
                    throw;
                }
            }
        });
        done = true;
    });
    JoinPumped competing_joiner{clock, competitor, &gate};
    REQUIRE(wait_until([&] { return started.load(); }));
    // Observe above the decorator lock: its serialization must not conceal a
    // driver transaction split into individually serialized SDK calls.
    wait_until([&] { return sdk.exposure_setup.load() || sdk.closed.load() || sdk.cancelled.load() || done.load(); },
               milliseconds(200));
    const bool finished_during_transition = done.load();
    gate.release = true;
    {
        ClockPump pump(clock);
        competitor.join();
        changer.join();
    }
    CHECK_FALSE(sdk.exposure_setup.load());
    CHECK_FALSE(sdk.closed.load());
    CHECK_FALSE(sdk.cancelled.load());
    if (reconnect) {
        CHECK_FALSE(finished_during_transition);
        CHECK(competing_error == 0);
        CHECK((mode_error == 0 || mode_error == AlpacaError::NotConnected));
        CHECK(driver->get_connected());
        CHECK(fake.physical_opens == 2);
        CHECK(fake.physical_closes == 1);
        CHECK(fake.ref_count("fake-qhy-0") == 1);
    } else {
        // The invalidated range may reject setup before it queues for I/O.
        if (competing_error == AlpacaError::DriverException) {
            CHECK(competing_message ==
                  "Exposure configuration is unknown after a failed readout mode change; "
                  "set ReadoutMode again or reconnect");
        } else {
            CHECK((competing_error == 0 || competing_error == AlpacaError::InvalidOperation));
        }
        CHECK(mode_error == 0);
        if (competing_error == 0) REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    }
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
    CHECK(fake.physical_opens == fake.physical_closes);
    CHECK(fake.underflow_closes == 0);
}

TEST_CASE("QHY Camera Driver - configuration writes refuse a blocked download without hiding abort",
          "[qhy][camera][unit][getter-stall][mode-review]") {
    const std::string setter =
        GENERATE("Gain", "Offset", "BinX", "BinY", "ReadoutMode", "NumX", "NumY", "StartX", "StartY");
    CAPTURE(setter);
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    gate.arm(fake, "get_single_frame");
    const auto hold_download = fake.before_call;
    std::atomic<bool> cancelled{false};
    fake.before_call = [&](const std::string& call) {
        if (call == "cancel_exposure" && gate.entered.load()) {
            cancelled = true;
            gate.release = true;
        }
        hold_download(call);
    };
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver, &gate};
    driver->set_connected(true);
    driver->start_exposure(1.0, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    std::atomic<bool> done{false};
    int write_error = -1;
    std::thread writer([&] {
        write_error = worker_code_of([&] {
            if (setter == "Gain")
                driver->set_gain(42);
            else if (setter == "Offset")
                driver->set_offset(17);
            else if (setter == "BinX")
                driver->set_bin_x(2);
            else if (setter == "BinY")
                driver->set_bin_y(2);
            else if (setter == "ReadoutMode")
                driver->set_readout_mode(1);
            else if (setter == "NumX")
                driver->set_num_x(32);
            else if (setter == "NumY")
                driver->set_num_y(24);
            else if (setter == "StartX")
                driver->set_start_x(0);
            else
                driver->set_start_y(0);
        });
        done = true;
    });
    JoinPumped write_joiner{clock, writer, &gate};
    const bool refused_while_blocked = wait_until([&] { return done.load(); }, milliseconds(500));
    cancelled = false;
    std::atomic<bool> abort_done{false};
    int abort_error = -1;
    std::thread aborter([&] {
        abort_error = worker_code_of([&] { driver->abort_exposure(); });
        abort_done = true;
    });
    JoinPumped abort_joiner{clock, aborter, &gate};
    const bool cancel_reached_download = wait_until([&] { return cancelled.load(); }, milliseconds(500));
    gate.release = true;
    pump_until(clock, [&] { return abort_done.load(); });
    aborter.join();
    writer.join();
    CHECK(refused_while_blocked);
    CHECK(write_error == AlpacaError::InvalidOperation);
    CHECK(cancel_reached_download);
    CHECK(abort_error == 0);
    CHECK_FALSE(driver->get_image_ready());
}

TEST_CASE("QHY Camera Driver - failed reinitialization after mode selection invalidates exposure limits",
          "[qhy][camera][unit][taskclock][metadata]") {
    check_failed_qhy_mode_configuration(true);
}

TEST_CASE("QHY Camera Driver - failed range refresh invalidates exposure limits",
          "[qhy][camera][unit][taskclock][metadata]") {
    check_failed_qhy_mode_configuration(false);
}

TEST_CASE("QHY Camera Driver - failed mode range refresh does not stop cooling or telemetry",
          "[qhy][camera][unit][taskclock][mode-review]") {
    struct CooledModeSDK : ModeSDK {
        CooledModeSDK() : ModeSDK(true) {}
        std::atomic<bool> fail_range{false};
        std::atomic<double> applied_target{100.0};
        QHYControlRange get_param_range(const std::string& id, int control_id) override {
            const auto range = ModeSDK::get_param_range(id, control_id);
            if (control_id == alpacacore::vendor::qhy::control::EXPOSURE && fail_range.load()) {
                throw alpacacore::AlpacaException("Injected exposure range failure", AlpacaError::DriverException);
            }
            return range;
        }
        void control_temp(const std::string& id, double target) override {
            ModeSDK::control_temp(id, target);
            applied_target = target;
        }
    } fake;
    FakeTaskClock clock;
    fake.read_directly = true;
    fake.temp_settle_step_c = 1e-9;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    REQUIRE(driver->get_cooler_on());
    REQUIRE(driver->get_ccd_temperature() == Catch::Approx(-5.0));
    const int initializations = fake.call_count("init_camera");
    fake.fail_range = true;
    CHECK(error_code_of([&] { driver->set_readout_mode(1); }) == AlpacaError::DriverException);
    CHECK(fake.call_count("init_camera") == initializations + 1);
    const auto require_invalid_range = [&] {
        CHECK(error_code_of([&] { (void)driver->get_exposure_min(); }) == AlpacaError::DriverException);
        CHECK(error_code_of([&] { (void)driver->get_exposure_max(); }) == AlpacaError::DriverException);
        CHECK(error_code_of([&] { driver->start_exposure(0.02, true); }) == AlpacaError::DriverException);
    };
    require_invalid_range();
    driver->set_set_ccd_temperature(-10.0);
    sdk.set_param("fake-qhy-0", alpacacore::vendor::qhy::control::CURTEMP, 12.5);
    const int temp_polls = fake.call_count("control_temp");
    const int telemetry_polls = fake.call_count("get_param");
    clock.advance(seconds(1));
    CHECK(clock.wait_for_woken_settled(seconds(2)));
    CHECK(clock.wait_for_waiters(2, seconds(2)));
    CHECK(fake.call_count("control_temp") > temp_polls);
    CHECK(fake.call_count("get_param") > telemetry_polls);
    CHECK(fake.applied_target.load() == -10.0);
    CHECK(driver->get_ccd_temperature() == Catch::Approx(12.5));
    CHECK(driver->get_cooler_on());
    require_invalid_range();
    fake.fail_range = false;
    require_invalid_range();
    driver->set_readout_mode(1);
    CHECK(driver->get_exposure_min() == 0.0001);
    CHECK(driver->get_exposure_max() == 3600.0);
    driver->start_exposure(0.02, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

TEST_CASE("QHY Camera Driver - cooling and telemetry stay off the SDK during a mode change",
          "[qhy][camera][unit][taskclock][mode-review]") {
    FakeTaskClock clock;
    SdkGate mode_gate;
    mode_gate.armed = false;  // Connect sets mode 0: only this case's own change is held
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    mode_gate.arm(fake, "set_readout_mode");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &mode_gate};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    REQUIRE_FALSE(mode_gate.entered.load());
    mode_gate.armed = true;

    int mode_error = -1;
    std::thread changer([&] { mode_error = worker_code_of([&] { driver->set_readout_mode(1); }); });
    JoinPumped mode_joiner{clock, changer, &mode_gate};
    REQUIRE(wait_until([&] { return mode_gate.entered.load(); }));
    const auto waits = clock.wait_count();
    clock.advance(seconds(1));
    const bool both_skipped_sdk = clock.wait_for_wait_count(waits + 2, seconds(5));
    mode_gate.release = true;
    changer.join();

    CHECK(both_skipped_sdk);
    CHECK(mode_error == 0);
    CHECK(driver->get_readout_mode() == 1);
}

TEST_CASE("QHY Camera Driver - disconnect does not wait out the telemetry sleep", "[qhy][camera][unit][taskclock]") {
    // open-astro#323. The telemetry worker polls CURTEMP once a second and
    // used a bare sleep_for, which is not interruptible, so setting the stop
    // flag did nothing until the current second elapsed. Every Connected=false
    // on a COOLED camera therefore blocked up to ~1 s -- most of ConformU's
    // 1.0 s STANDARD budget for that call, spent on a sleep the driver had
    // already decided to abandon, leaving none for the SDK close on a slow
    // device.
    //
    // has_cooler is the sole condition that starts the thread, so the cooled
    // fake is the one that reproduces it. The disconnect is stepped rather
    // than run with no advance(): wait_for_body() polls the slot in 20 ms
    // clock sleeps, which would park without one.
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    FakeTaskClock clock;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};

    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // Both workers (telemetry and temp control, cooler_on_ starts true) in
    // their 1 s wait, so this measures the wait and not the startup.
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));

    // A woken wait costs a step or two of virtual time; a waited-out one 1 s.
    CHECK(disconnect_stepping(clock, *driver) < milliseconds(500));
    REQUIRE_FALSE(driver->get_connected());
}

TEST_CASE("QHY Camera Driver - disconnect does not wait out the temperature worker's sleep",
          "[qhy][camera][unit][taskclock]") {
    // The other polling worker #323 changed. cooler_on_ is constructed true
    // and the temp-control worker starts on connect whenever has_cooler and
    // cooler_on_ both hold, so the telemetry case above already runs it
    // (reverting only the temp worker's wait_for to sleep_for turns that
    // case red too); this case says so explicitly and pins it through
    // the public setter, so the coverage does not hinge on a constructor
    // default a later change could flip.
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    FakeTaskClock clock;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_cooler_on(true);
    REQUIRE(driver->get_cooler_on());

    REQUIRE(clock.wait_for_waiters(2, seconds(2)));

    CHECK(disconnect_stepping(clock, *driver) < milliseconds(500));
    REQUIRE_FALSE(driver->get_connected());
}

TEST_CASE("QHY Camera Driver - a failing CURTEMP poll keeps CCDTemperature InvalidOperation",
          "[qhy][camera][unit][taskclock]") {
    // The telemetry worker polls before its first wait, so once both workers
    // wait the failed poll has run.
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    fake.throw_from.insert("get_param");
    FakeTaskClock clock;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};

    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    CHECK(error_code_of([&] { (void)driver->get_ccd_temperature(); }) == AlpacaError::InvalidOperation);
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

TEST_CASE("QHY Camera Driver - CCDTemperature distinguishes a missing sensor from a failed poll",
          "[qhy][camera][unit][taskclock]") {
    enum class Sensor { Present, Missing, ProbeFailed };
    struct TemperatureSDK : LockedQHYSDK {
        using LockedQHYSDK::LockedQHYSDK;
        std::atomic<Sensor> sensor{Sensor::Present};

        bool is_control_available(const std::string& id, int control) override {
            if (control == alpacacore::vendor::qhy::control::CURTEMP) {
                const Sensor state = sensor.load();
                if (state == Sensor::Missing) return false;
                if (state == Sensor::ProbeFailed) {
                    throw alpacacore::AlpacaException("CCD temperature probe failed", AlpacaError::DriverException);
                }
            }
            return LockedQHYSDK::is_control_available(id, control);
        }
    };
    FakeTaskClock clock;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    fake.temp_settle_step_c = 1e-9;
    TemperatureSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));

    const auto poll = [&](Sensor state) {
        sdk.sensor = state;
        const auto waits = clock.wait_count();
        clock.advance(seconds(1));
        REQUIRE(clock.wait_for_wait_count(waits + 2, seconds(2)));
    };
    const auto temperature = [&] { (void)driver->get_ccd_temperature(); };
    poll(Sensor::Missing);
    require_alpaca_error(temperature, AlpacaError::PropertyNotImplemented);
    poll(Sensor::ProbeFailed);
    require_alpaca_error(temperature, AlpacaError::PropertyNotImplemented);
    poll(Sensor::Present);
    CHECK(driver->get_ccd_temperature() == Catch::Approx(-5.0));
    poll(Sensor::ProbeFailed);
    require_alpaca_error(temperature, AlpacaError::InvalidOperation);
}

TEST_CASE("QHY Camera Driver - above maximum exposure preserves the acquisition in flight",
          "[qhy][camera][unit][taskclock][metadata]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    fake.param_ranges[alpacacore::vendor::qhy::control::EXPOSURE].max = 5'000'000.0;
    gate.arm(fake, "get_single_frame");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    const bool changed_mode = GENERATE(false, true);
    if (changed_mode) {
        fake.param_ranges[alpacacore::vendor::qhy::control::EXPOSURE].max = 3'000'000.0;
        driver->set_readout_mode(1);
    }
    const double maximum = driver->get_exposure_max();
    CHECK(maximum == (changed_mode ? 3.0 : 5.0));
    for (double duration : {-1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        require_alpaca_error([&] { driver->start_exposure(duration, true); }, AlpacaError::InvalidValue);
    }
    driver->start_exposure(2.0, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    const int cancellations = fake.call_count("cancel_exposure");
    const int range_reads = fake.call_count("get_param_range");
    std::atomic<bool> done{false};
    int error = 0;
    std::thread rejecter([&] {
        error = worker_code_of([&] { driver->start_exposure(maximum + 1.0, true); });
        done = true;
    });
    JoinPumped joiner{clock, rejecter, &gate};
    REQUIRE(wait_until([&] { return done.load(); }));  // must not wait behind the held SDK download
    rejecter.join();
    CHECK(error == AlpacaError::InvalidValue);
    CHECK(fake.call_count("cancel_exposure") == cancellations);
    CHECK(fake.call_count("get_param_range") == range_reads);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    gate.release = true;
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    CHECK(driver->get_last_exposure_duration() == 2.0);
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

// #1736: the exposure setup runs on the caller's thread before the session publishes Exposing, so a setup call that
// fails is the StartExposure's own DriverException and the camera stays ready: nothing armed, the reservation
// released, the earlier frame and LastExposure kept.
TEST_CASE("QHY Camera Driver - a failed exposure setup answers DriverException and leaves the camera ready",
          "[qhy][camera][unit][taskclock][metadata]") {
    const auto failing_call =
        GENERATE("set_param", "is_control_available", "set_resolution", "set_bin_mode", "set_bits_mode");
    const bool previous_success = GENERATE(false, true);
    CAPTURE(failing_call, previous_success);
    FakeTaskClock clock;
    auto fake = make_fake();
    fake.read_directly = true;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver};
    driver->set_connected(true);
    std::chrono::system_clock::time_point previous_start{};
    if (previous_success) {
        driver->start_exposure(0.02, true);
        REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
        previous_start = driver->get_last_exposure_start_time();
    }
    const int arms = fake.call_count("start_single_frame");
    fake.throw_from.insert(failing_call);
    CHECK(error_code_of([&] { start_stepping(clock, *driver, 1.0, false); }) == AlpacaError::DriverException);
    fake.throw_from.clear();
    CHECK(fake.call_count("start_single_frame") == arms);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(driver->get_image_ready() == previous_success);
    CHECK_NOTHROW(driver->set_gain(12));  // the reservation was released: settings are writable
    if (previous_success) {
        CHECK(driver->get_last_exposure_duration() == 0.02);
        CHECK(driver->get_last_exposure_start_time() == previous_start);
    } else {
        alpacacore::test::require_last_exposure_unset(*driver);
    }
    start_stepping(clock, *driver, 1.0);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    CHECK(driver->get_last_exposure_duration() == 1.0);
}

TEST_CASE("QHY Camera Driver - an unpolled deadline rejects a late successful frame",
          "[qhy][camera][unit][taskclock][metadata]") {
    // Observe worker completion without calling a getter that could expire the deadline itself.
    struct ObservedSDK : LockedQHYSDK {
        using LockedQHYSDK::LockedQHYSDK;
        std::shared_ptr<std::atomic<bool>> running;
        void register_exposure_worker(const std::string& id, std::shared_ptr<std::atomic<bool>> flag) override {
            running = flag;
            LockedQHYSDK::register_exposure_worker(id, std::move(flag));
        }
    };
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    gate.arm(fake, "get_single_frame");
    gate.armed = false;
    ObservedSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    const bool previous_success = GENERATE(false, true);
    std::chrono::system_clock::time_point previous_start{};
    if (previous_success) {
        driver->start_exposure(0.02, true);
        REQUIRE(wait_until([&] { return !sdk.running->load(); }));
        REQUIRE(driver->get_image_ready());
        previous_start = driver->get_last_exposure_start_time();
    }
    gate.armed = true;
    start_stepping(clock, *driver, 2.0);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    clock.advance(seconds(63));  // exposure + default 60s margin, with no watchdog getter
    gate.release = true;
    REQUIRE(wait_until([&] { return !sdk.running->load(); }));
    if (previous_success) {
        CHECK(driver->get_last_exposure_duration() == 0.02);
        CHECK(driver->get_last_exposure_start_time() == previous_start);
    } else {
        alpacacore::test::require_last_exposure_unset(*driver);
    }
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { (void)driver->get_image_array(); }) == AlpacaError::DriverException);
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

TEST_CASE("QHY Camera Driver - the exposure watchdog expires on the injected clock", "[qhy][camera][unit][taskclock]") {
    // Falsified by: qhy_camera_driver.cpp building session_ on
    // util::default_task_clock() instead of the injected clock_ (virtual time
    // then never reaches the session's watchdog deadline).
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    gate.arm(fake, "get_single_frame");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, {}, seconds(1), clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    driver->start_exposure(2.0, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));

    // Deadline = 2 s exposure + 1 s margin on the fake clock.
    clock.advance(milliseconds(2999));
    CHECK_FALSE(driver->get_image_ready());
    clock.advance(milliseconds(1));
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == alpacacore::AlpacaError::DriverException);

    gate.release = true;
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

TEST_CASE("QHY Camera Driver - a watchdog timeout is raised by ImageReady and ImageArray without CameraState",
          "[qhy][camera][unit][taskclock]") {
    // Observe worker completion without calling a getter that could expire the deadline itself.
    struct ObservedSDK : LockedQHYSDK {
        using LockedQHYSDK::LockedQHYSDK;
        std::shared_ptr<std::atomic<bool>> running;
        void register_exposure_worker(const std::string& id, std::shared_ptr<std::atomic<bool>> flag) override {
            running = flag;
            LockedQHYSDK::register_exposure_worker(id, std::move(flag));
        }
    };
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    gate.arm(fake, "get_single_frame");
    ObservedSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, {}, seconds(1), clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    clock.advance(seconds(2));  // 0.05 s exposure + 1 s margin
    // Only the two image getters are polled: CameraState is never read.
    const auto code_of_ready = [&] { return error_code_of([&] { (void)driver->get_image_ready(); }); };
    const auto code_of_array = [&] { return error_code_of([&] { (void)driver->get_image_array(); }); };
    CHECK(code_of_ready() == alpacacore::AlpacaError::DriverException);
    CHECK(code_of_array() == alpacacore::AlpacaError::DriverException);
    // The frame arrives late: the stored failure must stand, not turn into a
    // ready image without a new StartExposure.
    gate.release = true;
    REQUIRE(wait_until([&] { return !sdk.running->load(); }));
    CHECK(code_of_ready() == alpacacore::AlpacaError::DriverException);
    CHECK(code_of_array() == alpacacore::AlpacaError::DriverException);
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

TEST_CASE("QHY Camera Driver - AbortExposure cancels the SDK exposure behind a watchdog failure",
          "[qhy][camera][unit][taskclock]") {
    // Falsified by: qhy_camera_driver.cpp cancel_running_exposure() returning
    // when nothing is exposing without stopping a body still in the SDK.
    struct ObservedSDK : LockedQHYSDK {
        using LockedQHYSDK::LockedQHYSDK;
        std::shared_ptr<std::atomic<bool>> running;
        void register_exposure_worker(const std::string& id, std::shared_ptr<std::atomic<bool>> flag) override {
            running = flag;
            LockedQHYSDK::register_exposure_worker(id, std::move(flag));
        }
    };
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    // The blocked frame call returns only when the driver cancels the SDK exposure.
    fake.before_call = [&](const std::string& fn) {
        if (fn == "get_single_frame") {
            gate.hold();
        } else if (fn == "cancel_exposure") {
            gate.release = true;
        }
    };
    ObservedSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, {}, seconds(1), clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    // The frame call stays blocked past the deadline: the watchdog marks the
    // exposure Failed while the worker still runs.
    clock.advance(seconds(2));
    REQUIRE(error_code_of([&] { (void)driver->get_image_ready(); }) == alpacacore::AlpacaError::DriverException);
    // The watchdog took the exposure away, so AbortExposure only stops the SDK exposure; the body returns on its
    // own and the next StartExposure waits for it (decision 0020 rules 2 and 5).
    std::atomic<bool> abort_done{false};
    std::thread aborter([&] {
        driver->abort_exposure();
        abort_done = true;
    });
    JoinPumped joiner{clock, aborter, &gate};
    pump_until(clock, [&] { return abort_done.load(); });
    REQUIRE(abort_done.load());
    CHECK(fake.call_count("cancel_exposure") == 1);
    CHECK(wait_until([&] { return !sdk.running->load(); }));
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    // Rule 3: the watchdog failure stays until the next StartExposure or a reconnect.
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == alpacacore::AlpacaError::DriverException);
}

TEST_CASE("QHY Camera Driver - a download in a slow readout mode extends the watchdog on the injected clock",
          "[qhy][camera][unit][taskclock]") {
    // Falsified by: qhy_camera_driver.cpp run_exposure() dropping its
    // CaptureControl::extend_deadline() call (the deadline then stays at 2 s
    // virtual).
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    fake.mem_length_override = 500'000;  // 1 s of transfer at the 500 kB/s floor
    gate.arm(fake, "get_single_frame");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, {}, seconds(1), clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    driver->set_readout_mode(1);
    driver->start_exposure(1.0, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));

    // Base deadline 1 s + 1 s margin = 2 s; extended = 1 s transfer + 15 s = 16 s.
    clock.advance(seconds(15));
    CHECK_FALSE(driver->get_image_ready());
    clock.advance(seconds(1));
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == alpacacore::AlpacaError::DriverException);

    gate.release = true;
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

TEST_CASE("QHY Camera Driver - the pre-download settle sleep waits on the injected clock",
          "[qhy][camera][unit][taskclock]") {
    // Falsified by: qhy_camera_driver.cpp exposure worker sleeping with
    // this_thread::sleep_for(1 s) (no waiter registers on the fake clock).
    FakeTaskClock clock;
    auto fake = make_fake();  // read_directly false: the worker settles for 1 s first
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, {}, seconds(60), clock);
    TeardownGuard guard{clock, driver};
    // The uncooled USB check waits on the clock too (#3897).
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, seconds(5)));
    driver->start_exposure(0.05, true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    CHECK(fake.call_count("get_single_frame") == 0);

    clock.advance(milliseconds(999));
    CHECK(fake.call_count("get_single_frame") == 0);
    clock.advance(milliseconds(1));
    CHECK(wait_until([&] { return driver->get_image_ready(); }));
    CHECK(fake.call_count("get_single_frame") == 1);

    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

// Issue #2292: a PulseGuide Duration had no upper bound; above kDefaultMaxPulseGuideMs it is InvalidValue, before any
// pulse starts.
TEST_CASE("QHY Camera Driver - a PulseGuide longer than the bound is InvalidValue and starts no pulse (#2292)",
          "[qhy][camera][unit][issue2292]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    int code = 0;
    try {
        driver->pulse_guide(0, alpacacore::kDefaultMaxPulseGuideMs + 1);
    } catch (const alpacacore::AlpacaException& ex) {
        code = ex.error_code();
    }
    CHECK(code == alpacacore::AlpacaError::InvalidValue);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// Falsified by: qhy_camera_driver.cpp get_is_pulse_guiding() answering false once the pulse's length has passed since
// PulseGuide, with the guide call still running (#3910).
TEST_CASE("QHY Camera Driver - IsPulseGuiding stays true until the guide call has returned",
          "[qhy][camera][unit][taskclock][issue3910]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    gate.arm(fake, "guide");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    REQUIRE(driver->get_can_pulse_guide());

    driver->pulse_guide(0, 500);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    clock.advance(seconds(10));
    CHECK(driver->get_is_pulse_guiding());

    gate.release = true;
    CHECK(wait_until([&] { return !driver->get_is_pulse_guiding(); }));
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

// Falsified by: qhy_camera_driver.cpp end_pulse() setting pulses_pending_ to 0 instead of counting one pulse out: the
// first of two pulses to end clears the flag while the other one waits or guides.
TEST_CASE("QHY Camera Driver - IsPulseGuiding stays true until the last of two overlapping pulses ends",
          "[qhy][camera][unit][taskclock][issue3910]") {
    FakeTaskClock clock;
    SdkGate first;
    SdkGate second;
    auto fake = make_fake();
    std::atomic<int> guides{0};
    fake.before_call = [&](const std::string& name) {
        if (name != "guide") return;
        const int n = ++guides;
        if (n == 1) first.hold();
        if (n == 2) second.hold();
    };
    // The fake itself, not LockedQHYSDK: both guide calls are inside the SDK, so the case picks which one ends first.
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", fake, clock);
    TeardownGuard guard{clock, driver, &first, nullptr, &second};
    driver->set_connected(true);
    driver->pulse_guide(0, 5000);
    REQUIRE(wait_until([&] { return first.entered.load(); }));
    driver->pulse_guide(2, 100);
    REQUIRE(wait_until([&] { return second.entered.load(); }));
    clock.advance(seconds(10));

    const bool newest_first = GENERATE(false, true);
    SdkGate& ends_first = newest_first ? second : first;
    SdkGate& ends_last = newest_first ? first : second;
    ends_first.release = true;
    CHECK_FALSE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, milliseconds(200)));
    ends_last.release = true;
    CHECK(wait_until([&] { return !driver->get_is_pulse_guiding(); }));
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

// Falsified by: qhy_camera_driver.cpp get_is_pulse_guiding() answering false once the pulse's length has passed since
// PulseGuide: the guide call still waits for the camera, so the pulse has not even started.
TEST_CASE("QHY Camera Driver - a pulse queued behind a readout is guiding until its own guide call ends",
          "[qhy][camera][unit][taskclock][issue3910]") {
    FakeTaskClock clock;
    SdkGate readout;
    auto fake = make_fake();
    fake.read_directly = true;
    readout.arm(fake, "get_single_frame");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &readout};
    driver->set_connected(true);
    driver->start_exposure(0.001, true);
    pump_until(clock, [&] { return readout.entered.load(); }, milliseconds(1));
    REQUIRE(readout.entered.load());

    driver->pulse_guide(0, 100);
    clock.advance(seconds(10));
    CHECK(driver->get_is_pulse_guiding());
    CHECK(fake.call_count("guide") == 0);
    readout.release = true;
    CHECK(wait_until([&] { return !driver->get_is_pulse_guiding(); }));
    CHECK(fake.call_count("guide") == 1);
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

// Falsified by: qhy_camera_driver.cpp pulse_guide() calling sdk_.guide() without its StillWanted check: the pulse goes
// out on the camera after the client disconnected.
TEST_CASE("QHY Camera Driver - a pulse queued behind a readout is not sent once the connection has ended",
          "[qhy][camera][unit][taskclock][issue3910]") {
    FakeTaskClock clock;
    SdkGate readout;
    auto fake = make_fake();
    fake.read_directly = true;
    readout.arm(fake, "get_single_frame");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &readout};
    driver->set_connected(true);
    driver->start_exposure(0.001, true);
    pump_until(clock, [&] { return readout.entered.load(); }, milliseconds(1));
    REQUIRE(readout.entered.load());
    driver->pulse_guide(0, 100);

    const bool destroy = GENERATE(false, true);
    std::thread stopper([&] {
        if (destroy) {
            driver.reset();
        } else {
            driver->set_connected(false);
        }
    });
    JoinPumped joiner{clock, stopper, &readout};
    REQUIRE(wait_until([&] { return fake.call_count("cancel_exposure") >= 1; }));  // the stop is under way
    readout.release = true;
    {
        ClockPump pump(clock);
        stopper.join();
        driver.reset();  // joins the pulse's body
    }
    CHECK(fake.call_count("guide") == 0);
}

// Falsified by: qhy_camera_driver.cpp pulse_guide() dropping its disconnecting_ check: a PulseGuide during a Disconnect
// returns as accepted and its pulse is never sent.
TEST_CASE("QHY Camera Driver - PulseGuide during a Disconnect is NotConnected", "[qhy][camera][unit][issue3910]") {
    FakeTaskClock clock;
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver};
    driver->set_connected(true);
    int code = -1;
    alpacacore::vendor::qhy::seams_for_testing(*driver).disconnect_stop.set(
        [&] { code = worker_code_of([&] { driver->pulse_guide(0, 100); }); });
    disconnect_stepping(clock, *driver);
    CHECK(code == AlpacaError::NotConnected);
    alpacacore::vendor::qhy::seams_for_testing(*driver).disconnect_stop.set({});
}

// Falsified by: qhy_camera_driver.cpp run_exposure() calling get_single_frame() without its StillWanted check: a stop
// after the last poll has nothing to cancel, and the read then blocks with no frame coming.
TEST_CASE("QHY Camera Driver - a stop between the last exposure poll and the readout never starts the readout",
          "[qhy][camera][unit][taskclock][issue3910]") {
    const std::string step = GENERATE("get_exposure_remaining", "get_mem_length", "wait for get_single_frame");
    const bool disconnect = GENERATE(false, true);
    CAPTURE(step, disconnect);
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    gate.arm(fake, step);
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));

    if (disconnect) {
        std::thread stopper([&] { driver->set_connected(false); });
        JoinPumped joiner{clock, stopper, &gate};
        REQUIRE(wait_until([&] { return fake.call_count("cancel_exposure") >= 1; }));
        gate.release = true;
        ClockPump pump(clock);
        stopper.join();
    } else {
        driver->abort_exposure();
        gate.release = true;
        // The abort's cancel, then the body's own as it gives the read up.
        CHECK(wait_until([&] { return fake.call_count("cancel_exposure") == 2; }));
        CHECK_FALSE(driver->get_image_ready());
        disconnect_stepping(clock, *driver);
    }
    CHECK(fake.call_count("get_single_frame") == 0);
}

// Falsified by: qhy_camera_driver.cpp run_exposure() asking only the session's stop reason before the read, not the
// stop the abort has recorded: the abort's cancel finds no read, and the read then blocks with no frame coming.
TEST_CASE("QHY Camera Driver - an AbortExposure still inside its SDK cancel keeps the readout from starting",
          "[qhy][camera][unit][taskclock][issue3910]") {
    // Holds the abort's cancel before the decorator's cancel lock, so the body's own cancel can pass it.
    struct HeldCancelSDK : LockedQHYSDK {
        using LockedQHYSDK::LockedQHYSDK;
        SdkGate gate;
        std::atomic<bool> first{true};
        void cancel_exposure(const std::string& id) override {
            if (first.exchange(false)) gate.hold();
            LockedQHYSDK::cancel_exposure(id);
        }
    };
    FakeTaskClock clock;
    SdkGate read;
    auto fake = make_fake();
    fake.read_directly = true;
    read.arm(fake, "wait for get_single_frame");
    HeldCancelSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &read};
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return read.entered.load(); }));

    std::thread aborter([&] { driver->abort_exposure(); });
    JoinPumped joiner{clock, aborter, &sdk.gate};
    REQUIRE(wait_until([&] { return sdk.gate.entered.load(); }));
    read.release = true;
    // The body gives the read up and sends its own cancel while the abort's is still in the SDK.
    CHECK(wait_until([&] { return fake.call_count("cancel_exposure") == 1; }));
    CHECK(fake.call_count("get_single_frame") == 0);
    sdk.gate.release = true;
    aborter.join();
    CHECK_FALSE(driver->get_image_ready());
    disconnect_stepping(clock, *driver);
}

// Falsified by: qhy_camera_driver.cpp start_exposure() not calling set_single_frame_timeout(), or
// single_frame_timeout_ms() leaving the exposure, the watchdog margin or the slow-mode allowance out.
TEST_CASE("QHY Camera Driver - StartExposure bounds the SDK's frame read past the driver's own deadline",
          "[qhy][camera][unit][taskclock][issue3910]") {
    struct Row {
        double exposure_s;
        int margin_s;
        int mode;
        std::uint32_t timeout_ms;
    };
    const auto row = GENERATE(Row{0.05, 1, 0, 60'000},     // never under the SDK's default
                              Row{300.0, 60, 0, 360'000},  // the exposure and the margin
                              Row{10.0, 60, 1, 970'000});  // 15 minutes more in a slow mode
    CAPTURE(row.exposure_s, row.mode);
    FakeTaskClock clock;
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, {}, seconds(row.margin_s), clock);
    TeardownGuard guard{clock, driver};
    driver->set_connected(true);
    if (row.mode != 0) driver->set_readout_mode(row.mode);
    driver->start_exposure(row.exposure_s, true);
    CHECK(fake.last_single_frame_timeout_ms == row.timeout_ms);
    disconnect_stepping(clock, *driver);
}

TEST_CASE("QHY Camera Driver - disconnect clears an active guide pulse before the clock epoch",
          "[qhy][camera][unit][taskclock]") {
    // A monotonic clock need not start at the epoch. Resetting the deadline to the epoch is
    // insufficient on its own because that deadline can still be in the future.
    class ClockBeforeEpoch final : public alpacacore::util::TaskClock {
    public:
        clock::time_point now() const override { return inner.now() - seconds(60); }

        bool wait_for(std::unique_lock<std::mutex>& lock, std::condition_variable& cv, std::chrono::nanoseconds timeout,
                      const std::function<bool()>& predicate) override {
            return inner.wait_for(lock, cv, timeout, predicate);
        }

        void sleep_for(std::chrono::nanoseconds duration) override { inner.sleep_for(duration); }

        FakeTaskClock inner;
    } clock;
    SdkGate gate;
    auto fake = make_fake();
    gate.arm(fake, "guide");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock.inner, driver, &gate};
    driver->set_connected(true);
    driver->pulse_guide(0, 500);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    REQUIRE(driver->get_is_pulse_guiding());

    int disconnect_error = -1;
    std::thread disconnector([&] { disconnect_error = worker_code_of([&] { driver->set_connected(false); }); });
    JoinPumped joiner{clock.inner, disconnector, &gate};
    REQUIRE(wait_until([&] {
        clock.inner.advance(milliseconds(20));
        return !driver->get_connected();
    }));
    REQUIRE(clock.now() < std::chrono::steady_clock::time_point{});
    CHECK(error_code_of([&] { (void)driver->get_is_pulse_guiding(); }) == AlpacaError::NotConnected);

    gate.release = true;
    ClockPump pump(clock.inner);
    disconnector.join();
    CHECK(disconnect_error == 0);
}

// #1736: the exposure body is never detached. A disconnect stops the SDK exposure, then waits for the body; when
// cancel_exposure() does not release the frame call, it waits for that one call (decision 0020, the QHY row, as on
// ZWO). The old driver gave up after 2 s of task-clock time and detached a body that still used the driver.
TEST_CASE("QHY Camera Driver - a disconnect joins an exposure body that cancel_exposure does not release",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    gate.arm(fake, "get_single_frame");
    ExposureObservedSDK sdk(fake);
    sdk.defer_close = true;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));

    std::atomic<bool> done{false};
    std::thread t([&] {
        driver->set_connected(false);
        done = true;
    });
    JoinPumped joiner{clock, t, &gate};
    pump_until(clock, [&] { return done.load(); }, milliseconds(2), 150);  // 3 s of task-clock time
    CHECK_FALSE(done.load());
    CHECK(fake.call_count("cancel_exposure") >= 1);
    gate.release = true;
    pump_until(clock, [&] { return done.load(); });
    REQUIRE(done.load());
    CHECK_FALSE(sdk.running->load());  // the body returned before the disconnect did
    CHECK(sdk.close_observed.load());
    sdk.LockedQHYSDK::close_camera("fake-qhy-0");
}

TEST_CASE("QHY Camera Driver - AbortExposure does not call SDK cancellation with an empty camera ID",
          "[qhy][camera][unit]") {
    // The fake deliberately accepts an empty ID reported by enumeration.
    auto fake = make_fake("");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera_by_index(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(3.0, true);
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Exposing);

    driver->abort_exposure();

    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(fake.call_count("cancel_exposure") == 0);
    driver->set_connected(false);
    sdk.close_camera("");
}

// Decision 0020 rule 5 (#1736, #3332): AbortExposure stops the SDK exposure first, then cancels the exposure without
// a join, so the body leaves the SDK on its own thread.
TEST_CASE("QHY Camera Driver - AbortExposure stops the SDK exposure before it cancels the body",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    std::atomic<int> cancels_while_held{0};
    auto fake = make_fake();
    fake.read_directly = true;
    hold_frame_until_cancel(fake, gate, cancels_while_held);
    ExposureObservedSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    driver->abort_exposure();
    CHECK(cancels_while_held.load() == 1);
    // cancel() does not join (#3332): the body leaves the SDK on its own thread once the woken call returns.
    CHECK(wait_until([&] { return !sdk.running->load(); }));
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());  // the frame the stopped call returned is not served
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

TEST_CASE("QHY Camera Driver - a disconnect during an exposure stops the SDK exposure before it joins the body",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    std::atomic<int> cancels_while_held{0};
    auto fake = make_fake();
    fake.read_directly = true;
    hold_frame_until_cancel(fake, gate, cancels_while_held);
    ExposureObservedSDK sdk(fake);
    sdk.defer_close = true;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
    CHECK(cancels_while_held.load() == 1);
    CHECK_FALSE(sdk.running->load());
    CHECK(sdk.close_observed.load());
    sdk.LockedQHYSDK::close_camera("fake-qhy-0");
    // A StartExposure after the disconnect answers NotConnected and arms nothing.
    const int arms = fake.call_count("start_single_frame");
    CHECK(error_code_of([&] { driver->start_exposure(0.05, true); }) == AlpacaError::NotConnected);
    CHECK(fake.call_count("start_single_frame") == arms);
}

// #2431: a Disconnect that runs while a StartExposure holds its reservation (rule 9) and has not yet published
// Exposing records an abort for that start, under mutex_, before it looks for a running exposure. The StartExposure
// is parked in the fake's register_exposure_worker (its last SDK call before session_.start()), and the disconnect in
// its stop hook, between its stop and disconnect_and_join(). Released in that window, the start runs no body and
// throws NotConnected. Without the abort, the start published Exposing, its body met disconnecting_ and returned
// with no image, and ImageReady raised "the exposure ended without an image" until the join cleared it.
TEST_CASE("QHY Camera Driver - a Disconnect during a reserved StartExposure ends it with NotConnected (#2431)",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    alpacacore::test::Latch disconnect_parked;
    auto fake = make_fake();
    fake.read_directly = true;
    gate.arm(fake, "register_exposure_worker");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    alpacacore::vendor::qhy::seams_for_testing(*driver).disconnect_stop.set([&] { disconnect_parked.block(); });

    std::atomic<int> start_error{-1};
    std::thread starter([&] { start_error = worker_code_of([&] { driver->start_exposure(0.05, true); }); });
    JoinPumped start_joiner{clock, starter, &gate};
    REQUIRE(wait_until([&] { return gate.entered.load(); }));  // reserved, settings written, not yet Exposing
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Idle);

    std::atomic<bool> disconnected{false};
    std::thread disconnector([&] {
        driver->set_connected(false);
        disconnected = true;
    });
    JoinPumped disconnect_joiner{clock, disconnector};
    const bool reached_stop_hook = disconnect_parked.wait_entered();
    if (!reached_stop_hook) {
        // Release both rendezvous before unwinding so the disconnector can finish.
        gate.release = true;
        disconnect_parked.release();
    }
    REQUIRE(reached_stop_hook);
    CHECK(driver->get_connected());  // the disconnect has not cleared Connected yet

    gate.release = true;
    starter.join();
    CHECK(start_error.load() == AlpacaError::NotConnected);
    CHECK(fake.call_count("start_single_frame") == 0);
    // Still inside the disconnect: no body ran, so no exposure is in flight and no failure was kept.
    CHECK(wait_until([&] { return driver->get_camera_state() == alpacacore::CameraState::Idle; }));
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == 0);

    disconnect_parked.release();
    pump_until(clock, [&] { return disconnected.load(); }, milliseconds(10));
    REQUIRE(disconnected.load());
    alpacacore::vendor::qhy::seams_for_testing(*driver).disconnect_stop.set({});

    driver->set_connected(true);
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == 0);
    CHECK_FALSE(driver->get_image_ready());
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

TEST_CASE("QHY Camera Driver - an aborted exposure start reports NotConnected after disconnect clears state",
          "[qhy][camera][unit]") {
    alpacacore::test::Latch register_exposure;
    alpacacore::test::Latch before_result;
    auto fake = make_fake();
    fake.before_call = [&](const std::string& call) {
        if (call != "register_exposure_worker") return;
        if (auto* watch = qhy_mutex_watch) {
            register_exposure.block();
            watch->pause = &before_result;
        }
    };
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    auto* state_lock = camera_state_lock(*driver);
    REQUIRE(state_lock != nullptr);

    auto exposure = std::async(std::launch::async, [&] {
        QhyMutexWatch watch(state_lock);
        return worker_code_of([&] { driver->start_exposure(0.05, true); });
    });
    REQUIRE(register_exposure.wait_entered());
    driver->abort_exposure();  // Records the abort before the session publishes a body.
    register_exposure.release();
    REQUIRE(before_result.wait_entered());

    // The exposure still owns the I/O lock. Disconnect publishes its cleared
    // state and then waits for that lock before closing the SDK handle.
    auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });
    const bool cleared = wait_until([&] { return !driver->get_connected(); });
    before_result.release();

    CHECK(cleared);
    CHECK(exposure.get() == AlpacaError::NotConnected);
    disconnect.get();
    CHECK(fake.call_count("start_single_frame") == 0);
}

TEST_CASE("QHY Camera Driver - configuration validation finishes while exposure setup holds the SDK",
          "[qhy][camera][unit][taskclock]") {
    using Camera = alpacacore::CameraDriver;
    struct Write {
        const char* property;
        void (*apply)(Camera&);
        int expected;
    };
    const auto write =
        GENERATE(Write{"Gain", [](Camera& c) { c.set_gain(42); }, AlpacaError::InvalidOperation},
                 Write{"Offset", [](Camera& c) { c.set_offset(17); }, AlpacaError::InvalidOperation},
                 Write{"BinX", [](Camera& c) { c.set_bin_x(2); }, AlpacaError::InvalidOperation},
                 Write{"NumX", [](Camera& c) { c.set_num_x(32); }, AlpacaError::InvalidOperation},
                 Write{"StartX", [](Camera& c) { c.set_start_x(0); }, AlpacaError::InvalidOperation},
                 // Not refused for the exposure (#3922): this fake camera has no cooler.
                 Write{"SetCCDTemperature", [](Camera& c) { c.set_set_ccd_temperature(-10.0); },
                       AlpacaError::PropertyNotImplemented},
                 Write{"ReadoutMode", [](Camera& c) { c.set_readout_mode(2); }, AlpacaError::InvalidValue});
    CAPTURE(write.property);
    FakeTaskClock clock;
    SdkGate setup;
    auto fake = make_fake();
    fake.read_directly = true;
    setup.arm(fake, "register_exposure_worker");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &setup};
    driver->set_connected(true);

    int exposure_error = -1;
    std::thread starter([&] { exposure_error = worker_code_of([&] { driver->start_exposure(0.05, true); }); });
    JoinPumped start_joiner{clock, starter, &setup};
    REQUIRE(wait_until([&] { return setup.entered.load(); }));
    auto writer = std::async(std::launch::async, [&] { return worker_code_of([&] { write.apply(*driver); }); });
    const bool completed_during_setup = writer.wait_for(milliseconds(500)) == std::future_status::ready;
    setup.release = true;
    starter.join();

    CHECK(completed_during_setup);
    CHECK(writer.get() == write.expected);
    CHECK(exposure_error == 0);
}

// Decision 0020 rule 9, the AbortExposure sibling of the #2431 case above: an AbortExposure that finds only a
// reservation records the abort and returns, and the StartExposure, parked in register_exposure_worker (its last SDK
// call before session_.start()), then returns without error, runs no body and arms nothing (#2942).
TEST_CASE("QHY Camera Driver - an AbortExposure during a reserved StartExposure ends it with no body (#2942)",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    gate.arm(fake, "register_exposure_worker");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    std::atomic<bool> ended_by_abort{false};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Debug, [&](alpacacore::logging::LogLevel, std::string_view message) {
            if (message.find("StartExposure ended by an AbortExposure") != std::string_view::npos) {
                ended_by_abort = true;
            }
        });

    std::atomic<int> start_error{-1};
    std::thread starter([&] { start_error = worker_code_of([&] { driver->start_exposure(0.05, true); }); });
    JoinPumped start_joiner{clock, starter, &gate};
    REQUIRE(wait_until([&] { return gate.entered.load(); }));  // reserved, settings written, not yet Exposing
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Idle);

    driver->abort_exposure();  // finds only the reservation: records the abort and returns at once
    CHECK(fake.call_count("cancel_exposure") == 0);
    gate.release = true;
    starter.join();
    CHECK(start_error.load() == 0);
    CHECK(ended_by_abort.load());
    CHECK(fake.call_count("start_single_frame") == 0);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());
    CHECK_NOTHROW(driver->set_gain(12));  // the reservation was released: settings are writable
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

// Decision 0020 rule 5: a stop during ExpQHYCCDSingleFrame may find nothing armed to cancel. The body must cancel
// what it started when the arm returns, even while the stopping thread is still in its SDK cancel call (#2942).
TEST_CASE("QHY Camera Driver - stopping during the arm call cancels before the first exposure poll (#2942)",
          "[qhy][camera][unit][taskclock]") {
    struct HoldFirstCancel : LockedQHYSDK {
        HoldFirstCancel(FakeQHYSDK& fake, SdkGate& gate) : LockedQHYSDK(fake), gate(gate) {}

        void cancel_exposure(const std::string& id) override {
            // Hold before the SDK's cancel lock so the exposure body can make its own cancel call.
            if (gate.armed.exchange(false)) gate.hold();
            LockedQHYSDK::cancel_exposure(id);
        }

        SdkGate& gate;
    };

    const bool destroying = GENERATE(false, true);
    CAPTURE(destroying);
    FakeTaskClock clock;
    SdkGate arm_gate;
    SdkGate cancel_gate;
    auto fake = make_fake();
    fake.read_directly = true;  // a body that missed the stop would go straight to get_exposure_remaining
    arm_gate.arm(fake, "start_single_frame");
    HoldFirstCancel sdk(fake, cancel_gate);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &arm_gate, nullptr, &cancel_gate};
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return arm_gate.entered.load(); }));

    std::atomic<bool> stopped{false};
    std::thread stopper([&] {
        if (destroying) {
            driver.reset();
        } else {
            driver->abort_exposure();
        }
        stopped = true;
    });
    JoinPumped joiner{clock, stopper, &arm_gate};
    const bool stop_marked = wait_until([&] { return cancel_gate.entered.load(); }, seconds(2));
    arm_gate.release = true;
    const bool body_cancelled = wait_until([&] { return fake.call_count("cancel_exposure") == 1; }, seconds(2));
    cancel_gate.release = true;
    CHECK(stop_marked);
    CHECK(body_cancelled);
    REQUIRE(wait_until([&] { return stopped.load(); }));
    stopper.join();
    CHECK(fake.call_count("cancel_exposure") == 2);
    CHECK(fake.call_count("get_exposure_remaining") == 0);
    CHECK(fake.call_count("get_single_frame") == 0);
    if (!destroying) {
        CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
        CHECK_FALSE(driver->get_image_ready());
        CHECK(disconnect_stepping(clock, *driver) < seconds(2));
    }
}

TEST_CASE("QHY Camera Driver - destruction stops the SDK exposure and joins a body inside its frame call",
          "[qhy][camera][unit][taskclock]") {
    const bool frame_ok = GENERATE(true, false);
    CAPTURE(frame_ok);
    FakeTaskClock clock;
    SdkGate gate;
    std::atomic<int> cancels_while_held{0};
    auto fake = make_fake();
    fake.read_directly = true;
    fake.frame_ok = frame_ok;
    hold_frame_until_cancel(fake, gate, cancels_while_held);
    ExposureObservedSDK sdk(fake);
    std::optional<bool> sdk_busy_at_stale_failure;
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view message) {
        // CaptureSession reports the stale failure after the exposure body has unwound but still owns its callable.
        if (message.starts_with("stale exposure failed: ")) sdk_busy_at_stale_failure = sdk.running->load();
    });
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    std::atomic<bool> destroyed{false};
    std::thread destroyer([&] {
        driver.reset();
        destroyed = true;
    });
    JoinPumped joiner{clock, destroyer, &gate};
    pump_until(clock, [&] { return destroyed.load(); });
    REQUIRE(destroyed.load());
    CHECK(cancels_while_held.load() == 1);
    CHECK_FALSE(sdk.running->load());
    if (!frame_ok) {
        REQUIRE(sdk_busy_at_stale_failure.has_value());
        CHECK_FALSE(*sdk_busy_at_stale_failure);
    }
}

// #1736: a body the watchdog failed can still be inside GetQHYCCDSingleFrame, holding the SDK call mutex every setup
// write takes. StartExposure stops it (cancel_exposure bypasses that mutex) and waits, at most
// CaptureSession::kStartTimeout on the task clock, for it to return before the setup.
TEST_CASE("QHY Camera Driver - StartExposure stops a body the watchdog left in the SDK and starts",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    std::atomic<int> cancels_while_held{0};
    auto fake = make_fake();
    fake.read_directly = true;
    hold_frame_until_cancel(fake, gate, cancels_while_held, milliseconds(0));
    ExposureObservedSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, {}, seconds(1), clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    clock.advance(seconds(2));  // 0.05 s exposure + 1 s margin: the watchdog fails it, the body stays in the SDK
    REQUIRE(error_code_of([&] { (void)driver->get_image_ready(); }) == AlpacaError::DriverException);

    std::atomic<bool> done{false};
    int code = -1;
    std::thread starter([&] {
        code = worker_code_of([&] { driver->start_exposure(0.05, true); });
        done = true;
    });
    JoinPumped joiner{clock, starter, &gate};
    pump_until(clock, [&] { return done.load(); });
    REQUIRE(done.load());
    CHECK(code == 0);
    CHECK(cancels_while_held.load() == 1);
    CHECK(wait_until([&] {
        try {
            return driver->get_image_ready();
        } catch (const alpacacore::AlpacaException&) {
            return false;
        }
    }));
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

TEST_CASE("QHY Camera Driver - StartExposure is refused while a cancelled body stays in the SDK",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    gate.arm(fake, "get_single_frame");  // the cancel does not release it
    ExposureObservedSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, {}, seconds(1), clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    clock.advance(seconds(2));
    REQUIRE(error_code_of([&] { (void)driver->get_image_ready(); }) == AlpacaError::DriverException);
    const int writes = fake.call_count("set_param");

    std::atomic<bool> done{false};
    int code = -1;
    std::thread starter([&] {
        code = worker_code_of([&] { driver->start_exposure(0.05, true); });
        done = true;
    });
    JoinPumped joiner{clock, starter, &gate};
    const auto waited = pump_until(clock, [&] { return done.load(); });
    REQUIRE(done.load());
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK(waited >= milliseconds(2000));  // CaptureSession::kStartTimeout of task-clock time
    CHECK(fake.call_count("cancel_exposure") >= 1);
    CHECK(fake.call_count("set_param") == writes);  // no setup write queued behind the held call
    gate.release = true;
    REQUIRE(wait_until([&] { return !sdk.running->load(); }));
    start_stepping(clock, *driver, 0.05);
    CHECK(wait_until([&] {
        try {
            return driver->get_image_ready();
        } catch (const alpacacore::AlpacaException&) {
            return false;
        }
    }));
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

// #2721 (decision 0020 rule 5): GetQHYCCDSingleFrame can block until the exposure ends, and
// cancel_exposure() need not wake it. The body polls GetQHYCCDExposureRemaining on the task clock and calls the frame
// call only once the exposure is over, so an AbortExposure or a Disconnect during the exposure returns without that
// call ever being released. The gate below holds the frame call and the cancel does not release it.
namespace {

// Runs `stop` on a helper thread; true when it returned within 5 s of real time without the gate being released.
bool stop_returns_while_frame_held(FakeTaskClock& clock, SdkGate& gate, const std::function<void()>& stop) {
    std::mutex m;
    std::condition_variable cv;
    bool done = false;
    std::thread t([&] {
        stop();
        std::lock_guard<std::mutex> lock(m);
        done = true;
        cv.notify_all();
    });
    JoinPumped joiner{clock, t, &gate};
    std::unique_lock<std::mutex> lock(m);
    return cv.wait_for(lock, seconds(5), [&] { return done; });
}

}  // namespace

TEST_CASE("QHY Camera Driver - AbortExposure during a long exposure does not wait for the frame call (#2721)",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    fake.exposure_remaining = 3'600'000;  // the SDK reports the exposure still running
    gate.arm(fake, "get_single_frame");   // the cancel does not release it
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, {}, seconds(1), clock);
    TeardownGuard guard{clock, driver, &gate};
    // The uncooled USB check waits on the clock too (#3897).
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, seconds(5)));
    driver->start_exposure(3600.0, true);
    // The body is parked: inside the frame call, or in its wait on the task clock.
    REQUIRE(wait_until([&] { return gate.entered.load() || clock.waiter_count() > 1; }));
    clock.advance(seconds(10));  // mid-exposure

    CHECK(stop_returns_while_frame_held(clock, gate, [&] { driver->abort_exposure(); }));
    CHECK_FALSE(gate.entered.load());
    CHECK(fake.call_count("get_single_frame") == 0);
    CHECK(fake.call_count("cancel_exposure") >= 1);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());
}

TEST_CASE("QHY Camera Driver - Disconnect during a long exposure does not wait for the frame call (#2721)",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    fake.exposure_remaining = 3'600'000;  // the SDK reports the exposure still running
    gate.arm(fake, "get_single_frame");   // the cancel does not release it
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, {}, seconds(1), clock);
    TeardownGuard guard{clock, driver, &gate};
    // The uncooled USB check waits on the clock too (#3897).
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, seconds(5)));
    driver->start_exposure(3600.0, true);
    REQUIRE(wait_until([&] { return gate.entered.load() || clock.waiter_count() > 1; }));
    clock.advance(seconds(10));  // mid-exposure

    CHECK(stop_returns_while_frame_held(clock, gate, [&] { driver->set_connected(false); }));
    CHECK_FALSE(gate.entered.load());
    CHECK(fake.call_count("get_single_frame") == 0);
    CHECK(fake.call_count("cancel_exposure") >= 1);
    CHECK_FALSE(driver->get_connected());
}

// #3332 (decision 0020 rule 5): cancellation may leave GetQHYCCDSingleFrame running until the SDK returns.
// Both rigs read out in under a second in December 2026. The gate models the slower case seen in August by
// holding the frame call past cancellation. AbortExposure drops the frame and returns while the call is held.
// Disconnect joins the body. StartExposure and settings wait up to the session's start bound.
namespace {

// Runs `call` on a helper thread; joined with the gate open and the clock pumped on every exit path.
struct HeldCall {
    FakeTaskClock& clock;
    SdkGate& gate;
    std::function<void()> call;
    std::atomic<bool> done{false};
    std::atomic<int> error{-1};
    std::thread thread{[this] {
        error = worker_code_of(call);
        done = true;
    }};
    JoinPumped joiner{clock, thread, &gate};
};

// Connects, starts a short exposure and returns once its body is inside the held frame call.
void start_held_readout(alpacacore::CameraDriver& driver, SdkGate& gate) {
    driver.set_connected(true);
    driver.start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
}

}  // namespace

TEST_CASE("QHY Camera Driver - AbortExposure during a readout the cancel does not wake returns and drops the frame",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    gate.arm(fake, "get_single_frame");  // the cancel does not release it
    ExposureObservedSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    start_held_readout(*driver, gate);

    HeldCall aborter{clock, gate, [&] { driver->abort_exposure(); }};
    CHECK(wait_until([&] { return aborter.done.load(); }, seconds(2)));
    CHECK(aborter.error.load() == 0);
    CHECK_FALSE(gate.release.load());
    CHECK(sdk.running->load());  // the body is still inside the frame call
    CHECK(fake.call_count("cancel_exposure") >= 1);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());

    gate.release = true;  // the readout ends: its frame is not served
    CHECK(wait_until([&] { return !sdk.running->load(); }));
    CHECK_FALSE(driver->get_image_ready());
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == 0);  // nothing kept as a failure
}

TEST_CASE("QHY Camera Driver - Disconnect during the aborted body's readout waits for it and closes after it",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    gate.arm(fake, "get_single_frame");  // the cancel does not release it
    ExposureObservedSDK sdk(fake);
    sdk.defer_close = true;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    start_held_readout(*driver, gate);
    HeldCall aborter{clock, gate, [&] { driver->abort_exposure(); }};
    REQUIRE(wait_until([&] { return aborter.done.load(); }, seconds(2)));

    // Rule 5's cancel() pattern (the maintainer decision on #3332): disconnect_and_join() joins the body, so the
    // Disconnect waits for the readout and never closes the camera under the frame call.
    HeldCall disconnect{clock, gate, [&] { driver->set_connected(false); }};
    CHECK_FALSE(wait_until([&] { return disconnect.done.load(); }, milliseconds(300)));
    CHECK_FALSE(sdk.close_observed.load());

    gate.release = true;
    pump_until(clock, [&] { return disconnect.done.load(); }, milliseconds(10));
    CHECK(disconnect.done.load());
    CHECK(disconnect.error.load() == 0);
    CHECK_FALSE(sdk.running->load());
    CHECK(sdk.close_observed.load());
    CHECK_FALSE(driver->get_connected());
    sdk.LockedQHYSDK::close_camera("fake-qhy-0");
}

TEST_CASE("QHY Camera Driver - AbortExposure during a readout the cancel wakes ends the body at once",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    std::atomic<int> cancels_while_held{0};
    auto fake = make_fake();
    fake.read_directly = true;
    hold_frame_until_cancel(fake, gate, cancels_while_held, milliseconds(0));
    ExposureObservedSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    start_held_readout(*driver, gate);

    driver->abort_exposure();
    CHECK(cancels_while_held.load() == 1);
    CHECK(wait_until([&] { return !sdk.running->load(); }, milliseconds(500)));
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());

    // The camera is usable at once: the next exposure runs and delivers its frame.
    HeldCall start{clock, gate, [&] { driver->start_exposure(0.05, true); }};
    pump_until(clock, [&] { return start.done.load(); }, milliseconds(10));
    CHECK(start.error.load() == 0);
    CHECK(wait_until([&] { return driver->get_image_ready(); }));
}

TEST_CASE("QHY Camera Driver - StartExposure during an aborted readout runs once it ends within the start bound",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    gate.arm(fake, "get_single_frame");  // the cancel does not release it
    ExposureObservedSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    start_held_readout(*driver, gate);
    HeldCall aborter{clock, gate, [&] { driver->abort_exposure(); }};
    REQUIRE(wait_until([&] { return aborter.done.load(); }, seconds(2)));

    HeldCall start{clock, gate, [&] { driver->start_exposure(0.05, true); }};
    pump_until(clock, [] { return false; }, milliseconds(2), 25);  // 500 ms of the 2 s bound, the readout held
    CHECK_FALSE(start.done.load());

    gate.armed = false;
    gate.release = true;
    pump_until(clock, [&] { return start.done.load(); }, milliseconds(10));
    CHECK(start.error.load() == 0);
    CHECK(wait_until([&] { return driver->get_image_ready(); }));
    CHECK(fake.call_count("get_single_frame") == 2);
}

TEST_CASE("QHY Camera Driver - StartExposure during an aborted readout past the start bound is refused, then runs",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    gate.arm(fake, "get_single_frame");  // keep the readout running past the two-second start bound
    ExposureObservedSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    start_held_readout(*driver, gate);
    HeldCall aborter{clock, gate, [&] { driver->abort_exposure(); }};
    REQUIRE(wait_until([&] { return aborter.done.load(); }, seconds(2)));

    {
        HeldCall start{clock, gate, [&] { driver->start_exposure(0.05, true); }};
        const auto waited = pump_until(clock, [&] { return start.done.load(); }, milliseconds(2));
        CHECK(start.done.load());
        CHECK(start.error.load() == AlpacaError::InvalidOperation);
        CHECK(waited >= seconds(2));  // the session's default start bound, CaptureSession::kStartTimeout
        CHECK_FALSE(gate.release.load());
        gate.armed = false;
        gate.release = true;
    }
    CHECK(wait_until([&] { return !sdk.running->load(); }));
    HeldCall start{clock, gate, [&] { driver->start_exposure(0.05, true); }};
    pump_until(clock, [&] { return start.done.load(); }, milliseconds(10));
    CHECK(start.error.load() == 0);
    CHECK(wait_until([&] { return driver->get_image_ready(); }));
}

TEST_CASE("QHY Camera Driver - BinX after AbortExposure waits for the aborted body's readout",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    gate.arm(fake, "get_single_frame");  // the cancel does not release it
    ExposureObservedSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    start_held_readout(*driver, gate);
    HeldCall aborter{clock, gate, [&] { driver->abort_exposure(); }};
    REQUIRE(wait_until([&] { return aborter.done.load(); }, seconds(2)));

    HeldCall writer{clock, gate, [&] { driver->set_bin_x(2); }};
    pump_until(clock, [] { return false; }, milliseconds(2), 25);  // 500 ms of the 2 s bound, the readout held
    CHECK_FALSE(writer.done.load());

    gate.armed = false;
    gate.release = true;
    pump_until(clock, [&] { return writer.done.load(); }, milliseconds(10));
    CHECK(writer.error.load() == 0);
    CHECK(driver->get_bin_x() == 2);
}

TEST_CASE("QHY Camera Driver - an exposure the SDK still reports running is read once its time has passed (#2721)",
          "[qhy][camera][unit][taskclock]") {
    std::atomic<int> first_remaining_logs{0};
    const alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Debug, [&](auto level, auto message) {
        if (level == alpacacore::logging::LogLevel::Debug &&
            message == "exposure body: first get_exposure_remaining = 3600000") {
            ++first_remaining_logs;
        }
    });
    FakeTaskClock clock;
    auto fake = make_fake();
    fake.read_directly = true;
    fake.exposure_remaining = 3'600'000;  // the SDK never reports the exposure over
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver};
    // The uncooled USB check waits on the clock too (#3897).
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, seconds(5)));
    const auto waits = clock.wait_count();
    driver->start_exposure(2.0, true);
    // The body has armed and waits in its poll: the exposure end is fixed on the task clock, so the advance wakes it.
    REQUIRE(clock.wait_for_wait_count(waits + 1, std::chrono::seconds(5)));
    clock.advance(milliseconds(100));
    REQUIRE(wait_until([&] { return fake.call_count("get_exposure_remaining") >= 2; }));
    CHECK(fake.call_count("get_single_frame") == 0);
    clock.advance(seconds(3));  // past the requested exposure, short of the watchdog

    CHECK(wait_until([&] { return driver->get_image_ready(); }, seconds(2)));
    CHECK(fake.call_count("get_single_frame") == 1);
    CHECK(first_remaining_logs.load() == 1);
}

TEST_CASE("QHY Camera Driver - the SDK completion boundary allows immediate readout",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    auto fake = make_fake();
    fake.read_directly = true;
    fake.exposure_remaining = 100;  // The QHY SDK defines 100 or less as exposure complete.
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver};
    driver->set_connected(true);

    driver->start_exposure(2.0, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }, seconds(2)));
    CHECK(fake.call_count("get_exposure_remaining") == 1);
    CHECK(fake.call_count("get_single_frame") == 1);
}

// Decision 0020 rule 2 (#2259 step 5): a second StartExposure while one exposes is refused; it neither cancels nor
// re-arms the exposure in flight, which goes on to deliver its frame. The driver used to supersede it.
TEST_CASE("QHY Camera Driver - a second StartExposure while one exposes is InvalidOperation and arms nothing",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    gate.arm(fake, "get_single_frame");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    driver->start_exposure(2.0, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    const int writes = fake.call_count("set_param");
    const int arms = fake.call_count("start_single_frame");
    const int cancels = fake.call_count("cancel_exposure");
    std::atomic<bool> done{false};
    int code = -1;
    std::thread second([&] {
        code = worker_code_of([&] { driver->start_exposure(1.0, true); });
        done = true;
    });
    JoinPumped joiner{clock, second, &gate};
    REQUIRE(wait_until([&] { return done.load(); }, milliseconds(500)));
    second.join();
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK(fake.call_count("set_param") == writes);
    CHECK(fake.call_count("start_single_frame") == arms);
    CHECK(fake.call_count("cancel_exposure") == cancels);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    gate.release = true;
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    CHECK(driver->get_last_exposure_duration() == 2.0);
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

TEST_CASE("QHY Camera Driver - cooler off accepted during disconnect stays off after reconnect",
          "[qhy][camera][unit][cooler-review]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    sdk.temperature_gate = &gate;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    REQUIRE(clock.wait_for_waiters(1, seconds(2)));  // telemetry; PID is held outside the SDK lock
    REQUIRE(driver->get_cooler_on());
    const auto waits_before_disconnect = clock.wait_count();

    std::atomic<bool> disconnected{false};
    std::thread disconnect([&] {
        driver->set_connected(false);
        disconnected = true;
    });
    JoinPumped joiner{clock, disconnect, &gate};
    // Telemetry can only exit its existing wait without an advance. The new
    // wait is disconnect reaping PID, after it published disconnecting_.
    REQUIRE(clock.wait_for_wait_count(waits_before_disconnect + 1, seconds(2)));
    REQUIRE(driver->get_connected());
    CHECK_NOTHROW(driver->set_cooler_on(false));
    CHECK_FALSE(driver->get_cooler_on());

    gate.release = true;
    pump_until(clock, [&] { return disconnected.load(); });
    REQUIRE(disconnected.load());
    disconnect.join();
    CHECK(sdk.pwm_off_writes.load() == 1);
    CHECK(sdk.pwm_writes_at_close.load() == 1);
    const int regulation_before_reconnect = sdk.regulation_calls.load();

    driver->set_connected(true);
    CHECK_FALSE(driver->get_cooler_on());
    REQUIRE(clock.wait_for_waiters(1, seconds(2)));
    clock.advance(seconds(1));
    REQUIRE(clock.wait_for_woken_settled(seconds(2)));
    disconnect_stepping(clock, *driver);
    CHECK(sdk.regulation_calls.load() == regulation_before_reconnect);
}

TEST_CASE("QHY Camera Driver - queued cooler off survives disconnect invalidating its worker",
          "[qhy][camera][unit][cooler-review]") {
    FakeTaskClock clock;
    WorkerStartGate gate(QHYWorker::CoolerOff);
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, gate.hook(), seconds(60), clock);
    TeardownGuard guard{clock, driver, nullptr, &gate};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    driver->set_cooler_on(false);
    REQUIRE(gate.wait_until_held());
    CHECK_FALSE(driver->get_cooler_on());
    const auto waits_before_disconnect = clock.wait_count();

    std::atomic<bool> disconnected{false};
    std::thread disconnect([&] {
        driver->set_connected(false);
        disconnected = true;
    });
    JoinPumped joiner{clock, disconnect, nullptr, &gate};
    // A new reap wait proves disconnect started before releasing the queued OFF.
    REQUIRE(clock.wait_for_wait_count(waits_before_disconnect + 1, seconds(2)));
    gate.release();
    pump_until(clock, [&] { return disconnected.load(); });
    REQUIRE(disconnected.load());
    disconnect.join();
    const int regulation_before_reconnect = sdk.regulation_calls.load();
    const int pwm_before_reconnect = sdk.pwm_off_writes.load();
    CHECK(pwm_before_reconnect == 1);
    CHECK(sdk.pwm_writes_at_close.load() == 1);

    driver->set_connected(true);
    CHECK_FALSE(driver->get_cooler_on());
    REQUIRE(clock.wait_for_waiters(1, seconds(2)));
    clock.advance(seconds(1));
    REQUIRE(clock.wait_for_woken_settled(seconds(2)));
    disconnect_stepping(clock, *driver);
    CHECK(sdk.regulation_calls.load() == regulation_before_reconnect);
    CHECK(sdk.pwm_off_writes.load() == pwm_before_reconnect);
}

TEST_CASE("QHY Camera Driver - newer cooler on supersedes an off worker before its state lock",
          "[qhy][camera][unit][cooler-review]") {
    FakeTaskClock clock;
    WorkerStartGate gate(QHYWorker::CoolerOff);
    auto exited = std::make_shared<std::atomic<bool>>(false);
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(
        0, "fake-qhy-0", sdk,
        [hook = gate.hook(), exited](QHYWorker worker) {
            if (worker == QHYWorker::CoolerOff) {
                // Thread exit, not hook return, proves its state/PWM tail ended.
                struct ExitSignal {
                    std::shared_ptr<std::atomic<bool>> flag;
                    ~ExitSignal() { flag->store(true); }
                };
                thread_local ExitSignal signal{exited};
                hook(worker);
            }
        },
        seconds(60), clock);
    TeardownGuard guard{clock, driver, nullptr, &gate};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    const int pwm_before_off = sdk.pwm_off_writes.load();
    driver->set_cooler_on(false);
    REQUIRE(gate.wait_until_held());
    CHECK_FALSE(driver->get_cooler_on());
    cooler_on_stepping(clock, *driver);
    REQUIRE(driver->get_cooler_on());

    gate.release();
    pump_until(clock, [&] { return exited->load(); });
    REQUIRE(exited->load());
    CHECK(driver->get_cooler_on());
    CHECK(sdk.pwm_off_writes.load() == pwm_before_off);
    disconnect_stepping(clock, *driver);
}

TEST_CASE("QHY Camera Driver - repeated cooler off still writes physical PWM zero once",
          "[qhy][camera][unit][cooler-review]") {
    const bool issued = GENERATE(false, true);
    CAPTURE(issued);
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    if (issued)
        sdk.pwm_gate = &gate;
    else
        sdk.temperature_gate = &gate;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    if (issued) {
        REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    } else {
        REQUIRE(wait_until([&] { return gate.entered.load(); }));
        REQUIRE(clock.wait_for_waiters(1, seconds(2)));
    }
    const int pwm_before_off = sdk.pwm_off_writes.load();
    const auto preparations_before_off = fake.call_count("prepare_cooler_off");

    driver->set_cooler_on(false);
    // Repeat while OFF either waits for PID or already owns the write in the SDK.
    if (issued) {
        pump_until(clock, [&] { return gate.entered.load(); });
        REQUIRE(gate.entered.load());
    } else {
        REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    }
    CHECK_FALSE(driver->get_cooler_on());
    CHECK_NOTHROW(driver->set_cooler_on(false));
    CHECK(fake.call_count("prepare_cooler_off") == preparations_before_off + 1);
    CHECK(sdk.pwm_off_writes.load() == pwm_before_off);
    gate.release = true;
    pump_until(clock, [&] { return sdk.pwm_off_writes.load() > pwm_before_off; });
    REQUIRE(sdk.pwm_off_writes.load() == pwm_before_off + 1);
    CHECK_FALSE(driver->get_cooler_on());
    disconnect_stepping(clock, *driver);
    CHECK(sdk.pwm_off_writes.load() == pwm_before_off + 1);
}

TEST_CASE("QHY Camera Driver - an idle temperature worker does not delay PWM zero",
          "[qhy][camera][unit][cooler-review]") {
    static thread_local bool on_cooler_off_worker = false;
    FakeTaskClock clock;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(
        0, "fake-qhy-0", sdk, [](QHYWorker worker) { on_cooler_off_worker = worker == QHYWorker::CoolerOff; },
        seconds(60), clock);
    TeardownGuard guard{clock, driver};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    REQUIRE(sdk.regulation_calls.load() == 1);

    // An unnecessary wait has no virtual-clock advance. Turn it into a completed test failure
    // instead of leaving the non-cancellable cleanup worker blocked during fixture teardown.
    clock.set_before_sleep([] {
        if (on_cooler_off_worker) throw std::runtime_error("cooler OFF waited after regulation was idle");
    });
    driver->set_cooler_on(false);
    const bool finished = wait_until([&] { return !sdk.off_running->load(); }, seconds(2));

    REQUIRE(finished);
    CHECK(sdk.pwm_off_writes.load() == 1);
    disconnect_stepping(clock, *driver);
}

TEST_CASE("QHY Camera Driver - off on off stops replacement regulation while PWM zero is in flight",
          "[qhy][camera][unit][cooler-review]") {
    const bool zero_already_written = GENERATE(false, true);
    CAPTURE(zero_already_written);
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    if (zero_already_written)
        sdk.pwm_return_gate = &gate;
    else
        sdk.pwm_gate = &gate;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    driver->set_cooler_on(false);
    pump_until(clock, [&] { return gate.entered.load(); });
    REQUIRE(gate.entered.load());  // The old PID worker has exited; zero is already issued.
    const int regulation_before_on = sdk.regulation_calls.load();
    cooler_on_stepping(clock, *driver);
    REQUIRE(driver->get_cooler_on());
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));  // replacement PID + telemetry
    const auto waits_before_tick = clock.wait_count();
    clock.advance(seconds(1));
    // OFF is deliberately held outside the clock; rendezvous only with the two pollers.
    REQUIRE(clock.wait_for_wait_count(waits_before_tick + 2, seconds(2)));
    CHECK(sdk.regulation_calls.load() == regulation_before_on);
    const int regulation_before_off = sdk.regulation_calls.load();
    driver->set_cooler_on(false);
    CHECK_FALSE(driver->get_cooler_on());
    gate.release = true;
    REQUIRE(wait_until([&] { return !sdk.off_running->load(); }));
    clock.advance(seconds(1));
    REQUIRE(clock.wait_for_woken_settled(seconds(2)));
    CHECK(sdk.pwm_off_writes.load() == 1);
    CHECK(sdk.regulation_calls.load() == regulation_before_off);
    CHECK_FALSE(driver->get_cooler_on());

    cooler_on_stepping(clock, *driver);
    REQUIRE(wait_until([&] { return sdk.regulation_calls.load() > regulation_before_off; }));
    CHECK(driver->get_cooler_on());
    disconnect_stepping(clock, *driver);
}

TEST_CASE("QHY Camera Driver - cooler off during cancelled worker retirement still issues zero",
          "[qhy][camera][unit][cooler-review][cooler-handoff]") {
    FakeTaskClock clock;
    WorkerStartGate start_gate(QHYWorker::CoolerOff);
    SdkGate release_gate;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    sdk.off_release_gate = &release_gate;
    auto driver =
        alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, start_gate.hook(), seconds(60), clock);
    TeardownGuard guard{clock, driver, &release_gate, &start_gate};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    driver->set_cooler_on(false);
    REQUIRE(start_gate.wait_until_held());
    cooler_on_stepping(clock, *driver);
    REQUIRE(driver->get_cooler_on());
    start_gate.release();
    pump_until(clock, [&] { return release_gate.entered.load(); });
    REQUIRE(release_gate.entered.load());  // Cancelled claim; running is still true.
    REQUIRE(sdk.off_running->load());

    std::atomic<bool> done{false};
    std::thread off([&] {
        driver->set_cooler_on(false);
        done = true;
    });
    JoinPumped joiner{clock, off, &release_gate};
    // Give the request a chance to land during retirement; a coordinated
    // implementation may wait until the retained action has been released.
    (void)wait_until([&] { return done.load(); }, milliseconds(200));
    release_gate.release = true;
    pump_until(clock, [&] { return done.load(); });
    REQUIRE(done.load());
    off.join();
    pump_until(clock, [&] { return sdk.pwm_off_writes.load() == 1; });
    CHECK(sdk.pwm_off_writes.load() == 1);
    CHECK(driver->get_connected());
    CHECK_FALSE(driver->get_cooler_on());
    disconnect_stepping(clock, *driver);
    CHECK(sdk.pwm_off_writes.load() == 1);
}

TEST_CASE("QHY Camera Driver - plain disconnect never requests physical cooler off",
          "[qhy][camera][unit][cooler-review]") {
    FakeTaskClock clock;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    disconnect_stepping(clock, *driver);
    CHECK(sdk.pwm_off_writes.load() == 0);
    CHECK(fake.call_count("prepare_cooler_off") == 0);
    CHECK(fake.physical_closes == 1);
    driver->set_connected(true);
    CHECK(driver->get_cooler_on());
}

// Turns the cooler off once and returns the lifecycle lock that path takes, for a QhyMutexWatch to pause on.
pthread_mutex_t* cooler_lifecycle_lock(alpacacore::CameraDriver& driver) {
    // The OFF path takes the lifecycle lock immediately before its second state check.
    QhyMutexWatch watch(camera_state_lock(driver));
    driver.set_cooler_on(false);
    return watch.before_second_state_lock;
}

TEST_CASE("QHY Camera Driver - a queued cooler off does not retry preparation after disconnect",
          "[qhy][camera][unit][cooler-review]") {
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);

    pthread_mutex_t* cooler_lock = cooler_lifecycle_lock(*driver);
    REQUIRE(cooler_lock != nullptr);
    REQUIRE(wait_until([&] { return sdk.off_running && !sdk.off_running->load(); }));
    fake.fail_from("prepare_cooler_off");

    alpacacore::test::Latch before_cooler_lock;
    auto off = std::async(std::launch::async, [&] {
        QhyMutexWatch watch(cooler_lock, &before_cooler_lock);
        return worker_code_of([&] { driver->set_cooler_on(false); });
    });
    REQUIRE(before_cooler_lock.wait_entered());
    driver->set_connected(false);
    const int preparations = fake.call_count("prepare_cooler_off");
    before_cooler_lock.release();

    CHECK(preparations == 2);  // The initial OFF and disconnect's failed attempt.
    CHECK(off.get() == 0);
    CHECK(fake.call_count("prepare_cooler_off") == preparations);
    CHECK_FALSE(driver->get_connected());
}

// Issue #3371. Falsified by: qhy_camera_driver.cpp set_cooler_on() its second state check without `|| disconnecting_`
// (the CoolerOn write starts the physical OFF itself while the disconnect tears the camera down)
TEST_CASE("QHY Camera Driver - a queued cooler off that meets a disconnect under way leaves the OFF to it",
          "[qhy][camera][unit][cooler-review][issue3371]") {
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    alpacacore::test::Latch disconnecting;
    alpacacore::test::Latch before_cooler_lock;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    pthread_mutex_t* cooler_lock = cooler_lifecycle_lock(*driver);
    REQUIRE(cooler_lock != nullptr);
    REQUIRE(wait_until([&] { return sdk.off_running && !sdk.off_running->load(); }));
    REQUIRE(sdk.pwm_off_writes.load() == 1);
    alpacacore::vendor::qhy::seams_for_testing(*driver).disconnect_stop.set([&] { disconnecting.block(); });

    auto off = std::async(std::launch::async, [&] {
        QhyMutexWatch watch(cooler_lock, &before_cooler_lock);
        return worker_code_of([&] { driver->set_cooler_on(false); });
    });
    alpacacore::test::ReleaseLatchOnExit release_off{before_cooler_lock};
    REQUIRE(before_cooler_lock.wait_entered());
    auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });
    alpacacore::test::ReleaseLatchOnExit release_disconnect{disconnecting};
    REQUIRE(disconnecting.wait_entered());
    before_cooler_lock.release();
    CHECK(off.get() == 0);
    CHECK(fake.call_count("prepare_cooler_off") == 1);  // only the first OFF so far

    disconnecting.release();
    disconnect.get();
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("prepare_cooler_off") == 2);
    CHECK(sdk.pwm_writes_at_close.load() == 2);  // the disconnect wrote the accepted OFF before the close
}

TEST_CASE("QHY Camera Driver - reconnect with cooler off does not enter the regulation start gate",
          "[qhy][camera][unit][cooler-review]") {
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, [](QHYWorker worker) {
        auto* watch = qhy_mutex_watch;
        if (worker == QHYWorker::Telemetry && watch) {
            // Telemetry takes the shared worker-start gate before taking the state lock.
            // Count any later entry into that gate on the connecting thread.
            watch->counted_lock = watch->before_last_state_lock;
        }
    });
    driver->set_connected(true);
    driver->set_cooler_on(false);
    REQUIRE(wait_until([&] { return sdk.off_running && !sdk.off_running->load(); }));
    driver->set_connected(false);
    auto* state_lock = camera_state_lock(*driver);
    REQUIRE(state_lock != nullptr);

    int regulation_start_entries = -1;
    pthread_mutex_t* start_gate = nullptr;
    {
        QhyMutexWatch watch(state_lock);
        driver->set_connected(true);
        start_gate = watch.counted_lock;
        regulation_start_entries = watch.counted_lock_entries;
    }
    REQUIRE(start_gate != nullptr);
    REQUIRE(start_gate != state_lock);
    CHECK_FALSE(driver->get_cooler_on());
    CHECK(regulation_start_entries == 0);
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - reconnect clears an unprepared cooler off before plain disconnect",
          "[qhy][camera][unit][cooler-review][cooler-reconnect]") {
    const bool asynchronous = GENERATE(false, true);
    CAPTURE(asynchronous);
    FakeTaskClock clock;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    fake.throw_from.insert("prepare_cooler_off");
    CoolerReviewSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver};
    const auto disconnect = [&] {
        if (asynchronous) {
            driver->disconnect();
            pump_until(clock, [&] { return !driver->get_connecting(); });
            REQUIRE_FALSE(driver->get_connecting());
        } else {
            disconnect_stepping(clock, *driver);
        }
        REQUIRE_FALSE(driver->get_connected());
    };
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    require_alpaca_error([&] { driver->set_cooler_on(false); }, alpacacore::AlpacaError::DriverException);
    disconnect();  // Preparation fails again; no action owns this Pending request.
    REQUIRE(fake.call_count("prepare_cooler_off") == 2);
    CHECK(sdk.pwm_off_writes.load() == 0);

    fake.throw_from.erase("prepare_cooler_off");  // All old workers have joined.
    driver->set_connected(true);
    CHECK_FALSE(driver->get_cooler_on());
    disconnect();  // No new OFF request in this connection.
    CHECK(fake.call_count("prepare_cooler_off") == 2);
    CHECK(sdk.pwm_off_writes.load() == 0);
    CHECK(fake.physical_opens == fake.physical_closes);
    CHECK(fake.underflow_closes == 0);
}

TEST_CASE("QHY Camera Driver - cooler handoffs respect existing reap bounds",
          "[qhy][camera][unit][cooler-measurement]") {
    // ON no longer waits at all; see "CoolerOn true does not wait for a stopped regulation body".
    const std::string operation = GENERATE("early OFF disconnect", "late OFF disconnect");
    const bool stuck_telemetry = GENERATE(false, true);
    CAPTURE(operation, stuck_telemetry);
    FakeTaskClock clock;
    SdkGate gate;
    SdkGate telemetry_gate;
    telemetry_gate.armed = false;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    sdk.temperature_gate = &gate;
    sdk.telemetry_gate = &telemetry_gate;
    QhyLogCapture logs;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver, &gate, nullptr, &telemetry_gate};
    driver->set_connected(true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    REQUIRE(clock.wait_for_waiters(1, seconds(2)));
    if (stuck_telemetry) {
        // A real telemetry call can queue behind the PID's physical-handle lock.
        telemetry_gate.armed = true;
        clock.advance(seconds(1));
        REQUIRE(wait_until([&] { return telemetry_gate.entered.load(); }));
    }
    if (operation == "early OFF disconnect") driver->set_cooler_on(false);
    const auto waits = clock.wait_count();
    std::atomic<bool> done{false};
    std::thread caller([&] {
        driver->set_connected(false);
        done = true;
    });
    JoinPumped joiner{clock, caller, &gate};
    REQUIRE(clock.wait_for_wait_count(waits + 1, seconds(2)));
    if (operation == "late OFF disconnect") driver->set_cooler_on(false);
    CHECK_FALSE(done.load());
    const auto spent = pump_until(clock, [&] { return done.load(); });
    INFO(operation << " elapsed virtual milliseconds: " << spent.count());
    CHECK(done.load());
    CHECK(spent <= milliseconds(2200));
    caller.join();
    gate.release = true;
    telemetry_gate.release = true;
    pump_until(clock, [&] { return !sdk.off_running->load(); });
    REQUIRE_FALSE(sdk.off_running->load());
    disconnect_stepping(clock, *driver);
}

TEST_CASE("QHY Camera Driver - PWM zero failures warn once per connection", "[qhy][camera][unit][cooler-logging]") {
    using alpacacore::logging::LogLevel;
    const std::string_view result = GENERATE("success", "standard exception", "nonstandard exception");
    CAPTURE(result);
    FakeTaskClock clock;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    if (result == "standard exception") fake.throw_from.insert("set_param");
    CoolerReviewSDK sdk(fake);
    QhyLogCapture logs;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    for (int connection = 0; connection < 2; ++connection) {
        driver->set_connected(true);
        for (int attempt = 0; attempt < 2; ++attempt) {
            sdk.throw_pwm = result == "nonstandard exception" ? 3 : 0;  // every attempt of this OFF
            driver->set_cooler_on(false);
            pump_until(clock, [&] { return !sdk.off_running->load(); });
            REQUIRE_FALSE(sdk.off_running->load());
        }
        disconnect_stepping(clock, *driver);
        REQUIRE_FALSE(driver->get_connected());
    }
    const auto levels = logs.levels("MANULPWM,0) failed");
    CHECK(logs.find("still running at reap deadline").empty());
    if (result != "success") {
        CHECK(levels == std::vector<LogLevel>{LogLevel::Warn, LogLevel::Info, LogLevel::Warn, LogLevel::Info});
    } else {
        CHECK(levels.empty());
        CHECK(sdk.pwm_off_writes.load() == 4);
    }
}

TEST_CASE("QHY Camera Driver - a nonstandard cooler worker exception releases cleanup and permits retry",
          "[qhy][camera][unit][cooler-exception]") {
    const bool from_action = GENERATE(false, true);
    CAPTURE(from_action);
    FakeTaskClock clock;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    sdk.throw_pwm = from_action ? 3 : 0;  // every attempt of the first OFF
    QhyLogCapture logs;
    std::atomic<bool> throw_once{true};
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(
        0, "fake-qhy-0", sdk,
        [&](QHYWorker worker) {
            if (!from_action && worker == QHYWorker::CoolerOff && throw_once.exchange(false)) throw 7;
        },
        seconds(60), clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);
    driver->set_cooler_on(false);
    pump_until(clock, [&] { return !sdk.off_running->load(); });
    REQUIRE_FALSE(sdk.off_running->load());
    if (from_action) {
        CHECK(logs.levels("MANULPWM,0) failed") ==
              std::vector<alpacacore::logging::LogLevel>{alpacacore::logging::LogLevel::Warn});
    } else {
        CHECK_FALSE(logs.find("Cooler OFF cleanup failed").empty());
    }
    CHECK(sdk.pwm_off_writes.load() == 0);
    driver->set_cooler_on(false);
    pump_until(clock, [&] { return !sdk.off_running->load(); });
    REQUIRE_FALSE(sdk.off_running->load());
    CHECK(sdk.pwm_off_writes.load() == 1);
    disconnect_stepping(clock, *driver);
    CHECK(fake.physical_opens == fake.physical_closes);
    CHECK(fake.underflow_closes == 0);
}

// Issue #3911: the cooler still runs when the camera refuses the PWM-zero write, so CoolerOn must not read false.
TEST_CASE("QHY Camera Driver - CoolerOn raises a CoolerOn=false the camera refused until the next write or reconnect",
          "[qhy][camera][unit][cooler-exception][issue3911]") {
    const std::string next = GENERATE("off", "on", "reconnect");
    CAPTURE(next);
    FakeTaskClock clock;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    sdk.throw_pwm = 3;
    sdk.pwm_error = AlpacaError::DriverException;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);
    driver->set_cooler_on(false);
    pump_until(clock, [&] { return !sdk.off_running->load(); });
    REQUIRE_FALSE(sdk.off_running->load());

    CHECK(sdk.pwm_attempts.load() == 3);
    CHECK(sdk.pwm_off_writes.load() == 0);
    CHECK(
        alpacacore::test::alpaca_error_message([&] { (void)driver->get_cooler_on(); }, AlpacaError::DriverException) ==
        "The cooler could not be turned off: SetQHYCCDParam(MANULPWM,0) failed: injected PWM-zero failure");

    if (next == "off") {
        driver->set_cooler_on(false);
        pump_until(clock, [&] { return !sdk.off_running->load(); });
        CHECK(sdk.pwm_off_writes.load() == 1);
        CHECK_FALSE(driver->get_cooler_on());
    } else if (next == "on") {
        cooler_on_stepping(clock, *driver);
        CHECK(driver->get_cooler_on());
    } else {
        disconnect_stepping(clock, *driver);
        driver->set_connected(true);
        CHECK_FALSE(driver->get_cooler_on());
    }
    disconnect_stepping(clock, *driver);
}

// Falsified by: qhy_camera_driver.cpp start_cooler_off_worker() retire() not taking the request lock: the next
// CoolerOn=false joins the worker that has given up, and the cooler stays on.
TEST_CASE("QHY Camera Driver - a CoolerOn=false while a failed one is still ending gets its own worker",
          "[qhy][camera][unit][cooler-exception][issue3911]") {
    FakeTaskClock clock;
    SdkGate ending;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    sdk.throw_pwm = 3;
    sdk.pwm_error = AlpacaError::DriverException;
    sdk.off_release_gate = &ending;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver, &ending};
    driver->set_connected(true);
    driver->set_cooler_on(false);
    pump_until(clock, [&] { return ending.entered.load(); });
    REQUIRE(ending.entered.load());

    std::atomic<bool> accepted{false};
    std::thread caller([&] {
        driver->set_cooler_on(false);
        accepted = true;
    });
    JoinPumped joiner{clock, caller, &ending};
    // The write waits for the old worker to end; one that does not wait returns well within this time.
    CHECK_FALSE(wait_until([&] { return accepted.load(); }, milliseconds(200)));
    ending.release = true;
    pump_until(clock, [&] { return sdk.pwm_off_writes.load() == 1; });
    CHECK(sdk.pwm_off_writes.load() == 1);
    CHECK_FALSE(driver->get_cooler_on());
    caller.join();
    disconnect_stepping(clock, *driver);
}

TEST_CASE("QHY Camera Driver - a PWM zero write the camera refuses is sent again after a pause",
          "[qhy][camera][unit][cooler-exception][issue3911]") {
    FakeTaskClock clock;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    sdk.throw_pwm = 2;
    sdk.pwm_error = AlpacaError::DriverException;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    driver->set_cooler_on(false);
    const auto spent = pump_until(clock, [&] { return !sdk.off_running->load(); });
    REQUIRE_FALSE(sdk.off_running->load());
    CHECK(spent >= milliseconds(500));
    CHECK(sdk.pwm_attempts.load() == 3);
    CHECK(sdk.pwm_off_writes.load() == 1);
    CHECK_FALSE(driver->get_cooler_on());
    disconnect_stepping(clock, *driver);
}

TEST_CASE("QHY Camera Driver - CoolerOn=true between two PWM zero attempts ends them",
          "[qhy][camera][unit][cooler-exception][issue3911]") {
    FakeTaskClock clock;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    sdk.throw_pwm = 1;
    sdk.pwm_error = AlpacaError::DriverException;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    driver->set_cooler_on(false);
    REQUIRE(wait_until([&] { return sdk.pwm_attempts.load() == 1; }));  // the clock stands still: it waits to retry
    cooler_on_stepping(clock, *driver);
    pump_until(clock, [&] { return !sdk.off_running->load(); });
    REQUIRE_FALSE(sdk.off_running->load());
    CHECK(sdk.pwm_attempts.load() == 1);
    CHECK(driver->get_cooler_on());

    driver->set_cooler_on(false);  // a new OFF starts its own worker
    pump_until(clock, [&] { return sdk.pwm_off_writes.load() == 1; });
    CHECK(sdk.pwm_off_writes.load() == 1);
    CHECK_FALSE(driver->get_cooler_on());
    disconnect_stepping(clock, *driver);
}

TEST_CASE("QHY Camera Driver - a CoolerOn=true during the last refused PWM zero attempt keeps CoolerOn true",
          "[qhy][camera][unit][cooler-exception][issue3911]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    sdk.throw_pwm = 1;
    sdk.pwm_error = AlpacaError::NotConnected;  // a camera that is gone gets no second write
    sdk.pwm_gate = &gate;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver, &gate};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    driver->set_cooler_on(false);
    pump_until(clock, [&] { return gate.entered.load(); });
    REQUIRE(gate.entered.load());
    const bool turned_on = GENERATE(true, false);
    CAPTURE(turned_on);
    if (turned_on) cooler_on_stepping(clock, *driver);
    gate.release = true;
    pump_until(clock, [&] { return !sdk.off_running->load(); });
    REQUIRE_FALSE(sdk.off_running->load());
    CHECK(sdk.pwm_attempts.load() == 1);
    if (turned_on) {
        CHECK(driver->get_cooler_on());
    } else {
        CHECK(error_code_of([&] { (void)driver->get_cooler_on(); }) == AlpacaError::DriverException);
    }
    disconnect_stepping(clock, *driver);
}

TEST_CASE("QHY Camera Driver - CoolerOn raises a CoolerOn=false whose write could not be started",
          "[qhy][camera][unit][cooler-exception][issue3911]") {
    FakeTaskClock clock;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    fake.fail_from("prepare_cooler_off");
    CoolerReviewSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);
    require_alpaca_error([&] { driver->set_cooler_on(false); }, AlpacaError::DriverException);
    CHECK(
        alpacacore::test::alpaca_error_message([&] { (void)driver->get_cooler_on(); }, AlpacaError::DriverException) ==
        "The cooler could not be turned off: the write could not be started");
    disconnect_stepping(clock, *driver);
}

TEST_CASE("QHY Camera Driver - failed cooler off cleanup still closes the camera",
          "[qhy][camera][unit][cooler-review]") {
    const std::string failure = GENERATE("prepare_cooler_off", "set_param");
    FakeTaskClock clock;
    QhyLogCapture logs;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    fake.throw_from.insert(failure);
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    if (failure == "prepare_cooler_off") {
        require_alpaca_error([&] { driver->set_cooler_on(false); }, alpacacore::AlpacaError::DriverException);
    } else {
        driver->set_cooler_on(false);
    }
    disconnect_stepping(clock, *driver);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.physical_opens == fake.physical_closes);
    CHECK(fake.underflow_closes == 0);
    CHECK_FALSE(
        logs.find(failure == "prepare_cooler_off" ? "Failed to prepare cooler OFF" : "MANULPWM,0) failed").empty());
}

TEST_CASE("QHY Camera Driver - cooler off retains its handle and the destructor waits for a late PID",
          "[qhy][camera][unit][cooler-review]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    sdk.temperature_gate = &gate;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    driver->set_cooler_on(false);
    REQUIRE(sdk.off_running);
    const auto elapsed = disconnect_stepping(clock, *driver);
    CHECK(elapsed < seconds(5));
    CHECK_FALSE(driver->get_connected());
    CHECK(sdk.pwm_off_writes.load() == 0);
    CHECK(fake.physical_closes == 0);
    const int open_attempts = fake.call_count("open_camera");
    CHECK(error_code_of([&] { driver->set_connected(true); }) == AlpacaError::InvalidOperation);
    CHECK(fake.call_count("open_camera") == open_attempts);
    CHECK(error_code_of([&] { driver->set_cooler_on(false); }) == AlpacaError::NotConnected);
    // Issue #1736: the OFF body and the stuck PID body are joined, never
    // detached, so destruction waits for the late PID and the PWM zero.
    std::atomic<bool> destroyed{false};
    std::thread destroyer([&] {
        driver.reset();
        destroyed = true;
    });
    JoinPumped joiner{clock, destroyer, &gate};
    CHECK_FALSE(wait_until([&] { return destroyed.load(); }, milliseconds(300)));
    CHECK(sdk.pwm_off_writes.load() == 0);
    gate.release = true;
    pump_until(clock, [&] { return destroyed.load(); }, milliseconds(10));
    REQUIRE(destroyed.load());
    CHECK_FALSE(sdk.off_running->load());
    CHECK(sdk.pwm_off_writes.load() == 1);
    CHECK(fake.physical_closes == 1);
    CHECK(fake.underflow_closes == 0);
}

TEST_CASE("QHY Camera Driver - a wedged cooler-off worker is reaped after 2 s of injected time and timed on it",
          "[qhy][camera][unit][taskclock]") {
    // Falsified by: qhy_camera_driver.cpp wait_for_cooler_off() reading
    // steady_clock::now(), or the cooler-off worker timing its SetParam call
    // with steady_clock::now() (the logged duration is then real milliseconds).
    FakeTaskClock clock;
    QhyLogCapture logs;
    SdkGate gate;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    gate.arm(fake, "set_param");
    gate.armed = false;  // the connect also calls set_param; only the worker's call is held
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    gate.armed = true;
    driver->set_cooler_on(false);
    // The worker first waits for the temperature thread to exit, polling every
    // 20 ms on the clock; step until it reaches the held SetParam call.
    pump_until(clock, [&] { return gate.entered.load(); });
    REQUIRE(gate.entered.load());

    const auto spent =
        disconnect_reaping(clock, *driver, logs, gate, "cooler-off worker still running at reap deadline");
    CHECK(spent >= milliseconds(2000));
    CHECK(spent < milliseconds(2500));

    REQUIRE(wait_until([&] { return !logs.find("SetQHYCCDParam(MANULPWM,0) returned OK after").empty(); }));
    // The call began before the 2 s reap and returned after it, on virtual time.
    CHECK(logged_ms(logs.find("returned OK after")) >= 2000);
}

TEST_CASE("QHY Camera Driver - a wedged temperature worker is reaped after 2 s of injected time",
          "[qhy][camera][unit][taskclock]") {
    // Falsified by: qhy_camera_driver.cpp wait_for_body() reading
    // steady_clock::now() or sleeping with this_thread::sleep_for.
    FakeTaskClock clock;
    QhyLogCapture logs;
    SdkGate gate;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    gate.arm(fake, "control_temp");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));

    const auto spent =
        disconnect_reaping(clock, *driver, logs, gate, "temp-control thread still running at reap deadline");
    CHECK(spent >= milliseconds(2000));
    CHECK(spent < milliseconds(2500));
}

TEST_CASE("QHY Camera Driver - CoolerOn true does not wait for a stopped regulation body in its SDK call",
          "[qhy][camera][unit][cooler-review]") {
    // Issue #1735 item 1 (tracked in #1736): the ON path used to reap the stopped
    // PID worker first, up to 2 s on the HTTP thread, then detach it.
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    sdk.temperature_gate = &gate;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver, &gate};
    driver->set_connected(true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    driver->set_cooler_on(false);
    std::atomic<bool> done{false};
    std::thread caller([&] {
        driver->set_cooler_on(true);
        done = true;
    });
    JoinPumped joiner{clock, caller, &gate};
    // No clock advance: an ON that waits on the clock never returns here.
    CHECK(wait_until([&] { return done.load(); }, milliseconds(1000)));
    CHECK(driver->get_cooler_on());
    gate.release = true;
}

TEST_CASE("QHY Camera Driver - destruction joins a regulation body still inside its SDK call",
          "[qhy][camera][unit][taskclock]") {
    // Issue #1736: a disconnect stops waiting after 2 s, but the body is never
    // detached; the destructor joins it once the SDK call returns.
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    gate.arm(fake, "control_temp");
    RetainedTemperatureSDK sdk(fake);
    sdk.defer_close = true;  // the held call keeps the decorator lock a real close would wait on
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    CHECK(disconnect_stepping(clock, *driver) <= milliseconds(2200));
    REQUIRE_FALSE(driver->get_connected());

    std::atomic<bool> destroyed{false};
    std::thread destroyer([&] {
        driver.reset();
        destroyed = true;
    });
    JoinPumped joiner{clock, destroyer, &gate};
    CHECK_FALSE(wait_until([&] { return destroyed.load(); }, milliseconds(300)));
    gate.release = true;
    CHECK(wait_until([&] { return destroyed.load(); }));
    CHECK(sdk.temperature_returned.load());
    sdk.LockedQHYSDK::close_camera("fake-qhy-0");
}

TEST_CASE("QHY Camera Driver - a finished older pulse does not clear a newer pulse's IsPulseGuiding",
          "[qhy][camera][unit][taskclock]") {
    // Issue #1736: each pulse body clears the flag only for its own pulse.
    FakeTaskClock clock;
    SdkGate first;
    SdkGate second;
    auto fake = make_fake();
    std::atomic<int> guides{0};
    fake.before_call = [&](const std::string& name) {
        if (name != "guide") return;
        const int n = ++guides;
        if (n == 1) first.hold();
        if (n == 2) second.hold();
    };
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &first, nullptr, &second};
    driver->set_connected(true);
    driver->pulse_guide(0, 5000);
    REQUIRE(wait_until([&] { return first.entered.load(); }));
    driver->pulse_guide(2, 5000);
    first.release = true;
    REQUIRE(wait_until([&] { return second.entered.load(); }));
    CHECK_FALSE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, milliseconds(300)));
    second.release = true;
    CHECK(wait_until([&] { return !driver->get_is_pulse_guiding(); }));
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

TEST_CASE("QHY Camera Driver - a refused regulation start leaves CoolerOn false",
          "[qhy][camera][unit][cooler-review]") {
    // Issue #1736: with three replaced regulation bodies still inside
    // ControlQHYCCDTemp, the slot refuses a fourth replacement after 2 s.
    // Nothing regulates then, so CoolerOn must not read true.
    const std::string path = GENERATE("CoolerOn=true", "CoolerOn=true with a concurrent CoolerOn=true", "reconnect",
                                      "reconnect with a concurrent CoolerOn=true");
    const bool concurrent = path.find("concurrent") != std::string::npos;
    const bool reconnect = path.rfind("reconnect", 0) == 0;
    CAPTURE(path);
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    sdk.temperature_gate = &gate;  // held outside the decorator lock, so every body can enter
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver, &gate};
    driver->set_connected(true);
    REQUIRE(wait_until([&] { return sdk.regulation_calls.load() == 1; }));
    // Each reconnect replaces the stuck body with a new one that sticks too:
    // the current body plus three stale ones.
    for (int calls = 2; calls <= 4; ++calls) {
        disconnect_stepping(clock, *driver);
        driver->set_connected(true);
        REQUIRE(wait_until([&] { return sdk.regulation_calls.load() == calls; }));
    }
    std::atomic<bool> done{false};
    int error = -1;
    if (reconnect) {
        disconnect_stepping(clock, *driver);
    } else {
        driver->set_cooler_on(false);
    }
    std::thread caller([&] {
        if (reconnect) {
            error = worker_code_of([&] { driver->set_connected(true); });
        } else {
            error = worker_code_of([&] { driver->set_cooler_on(true); });
        }
        done = true;
    });
    JoinPumped joiner{clock, caller, &gate};
    // A client ON that arrives while the first refused start waits keeps its own
    // outcome: the first rollback must not undo it silently.
    std::atomic<bool> client_done{false};
    int client_error = -1;
    std::thread client;
    JoinPumped client_joiner{clock, client, &gate};
    if (concurrent) {
        // Telemetry and cooler-off cleanup also use this clock. Only the caller waiting for room in the
        // saturated temperature slot proves the first start owns the start mutex before the client runs.
        REQUIRE(clock.wait_for_waiter_thread(caller.get_id(), seconds(2)));
        client = std::thread([&] {
            client_error = worker_code_of([&] { driver->set_cooler_on(true); });
            client_done = true;
        });
        std::this_thread::sleep_for(milliseconds(200));  // let it queue on the start mutex
    } else {
        client_done = true;
    }
    pump_until(clock, [&] { return done.load() && client_done.load(); }, milliseconds(10));
    REQUIRE(done.load());
    REQUIRE(client_done.load());
    CHECK(error == (reconnect ? 0 : AlpacaError::InvalidOperation));
    if (concurrent) {
        CHECK(client_error == AlpacaError::InvalidOperation);
    }
    CHECK(driver->get_connected());
    CHECK_FALSE(driver->get_cooler_on());
    CHECK(sdk.regulation_calls.load() == 4);
}

TEST_CASE("QHY Camera Driver - a pulse refused behind three queued pulses keeps IsPulseGuiding",
          "[qhy][camera][unit][taskclock]") {
    // Issue #1736: the fifth pulse finds three older ones still queued behind a
    // held guide call; the slot refuses it after 2 s. Older pulses still guide, so
    // the flag stays set.
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    gate.arm(fake, "guide");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    for (int i = 0; i < 4; ++i) {
        driver->pulse_guide(0, 5000);
    }
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    // Two refused pulses at once, like a guider's RA and Dec pair.
    std::atomic<int> done{0};
    int error = -1;
    int second_error = -1;
    std::thread caller([&] {
        error = worker_code_of([&] { driver->pulse_guide(1, 60000); });
        ++done;
    });
    JoinPumped joiner{clock, caller, &gate};
    std::thread second([&] {
        second_error = worker_code_of([&] { driver->pulse_guide(2, 60000); });
        ++done;
    });
    JoinPumped second_joiner{clock, second, &gate};
    const auto spent = pump_until(clock, [&] { return done.load() == 2; }, milliseconds(10));
    REQUIRE(done.load() == 2);
    CHECK(error == AlpacaError::InvalidOperation);
    CHECK(second_error == AlpacaError::InvalidOperation);
    CHECK(spent >= milliseconds(2000));
    CHECK(driver->get_is_pulse_guiding());
    // Once the older pulses finish, the newest of them clears the flag; the
    // refused 60 s pulse must not hold it (no clock advance here).
    gate.release = true;
    CHECK(wait_until([&] { return !driver->get_is_pulse_guiding(); }));
}

TEST_CASE("QHY Camera Driver - the polling workers wait a second on the injected clock",
          "[qhy][camera][unit][taskclock]") {
    // Falsified by: the polling bodies waiting with something other than
    // OperationContext::wait_for (no waiter registers on the task clock, and the
    // workers poll on real time instead of the advance below).
    FakeTaskClock clock;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));  // temperature + telemetry
    const int temp_polls = fake.call_count("control_temp");
    const int telemetry_polls = fake.call_count("get_param");
    REQUIRE(temp_polls >= 1);

    clock.advance(milliseconds(999));
    CHECK(fake.call_count("control_temp") == temp_polls);
    CHECK(fake.call_count("get_param") == telemetry_polls);
    clock.advance(milliseconds(1));
    CHECK(wait_until([&] { return fake.call_count("control_temp") > temp_polls; }));
    CHECK(wait_until([&] { return fake.call_count("get_param") > telemetry_polls; }));

    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

TEST_CASE("QHY Camera Driver - the polling workers skip a cycle during an exposure on the injected clock",
          "[qhy][camera][unit][taskclock]") {
    // Falsified by: qhy_camera_driver.cpp telemetry worker's exposing-branch
    // wait using condition_variable::wait_for (only one waiter registers
    // after the advance below).
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    fake.read_directly = true;
    gate.arm(fake, "get_single_frame");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, {}, seconds(600), clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    driver->start_exposure(5.0, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    const int temp_polls = fake.call_count("control_temp");
    const int telemetry_polls = fake.call_count("get_param");

    clock.advance(seconds(1));
    CHECK(clock.wait_for_woken_settled(seconds(2)));
    CHECK(clock.wait_for_waiters(2, seconds(2)));  // both back in a wait, neither polled
    CHECK(fake.call_count("control_temp") == temp_polls);
    CHECK(fake.call_count("get_param") == telemetry_polls);

    gate.release = true;
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

TEST_CASE("QHY Camera Driver - a CCDTemperature reading over 10 s old is refused through an exposure (#3924)",
          "[qhy][camera][unit][taskclock][issue3924]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    fake.read_directly = true;
    gate.arm(fake, "get_single_frame");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, {}, seconds(600), clock);
    TeardownGuard guard{clock, driver, &gate};
    const auto in_state = [&] {
        const auto state = driver->get_device_state();
        return std::any_of(state.begin(), state.end(), [](const auto& s) { return s.name == "CCDTemperature"; });
    };
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    const double before = driver->get_ccd_temperature();
    driver->start_exposure(1.0, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    const int reads = fake.call_count("get_param");
    const int regulation = fake.call_count("control_temp");

    // The reading's age is counted on the driver's clock from the read, so it is at the limit here.
    clock.advance(seconds(10));
    REQUIRE(clock.wait_for_woken_settled(seconds(2)));
    CHECK(driver->get_ccd_temperature() == Catch::Approx(before));
    CHECK(in_state());

    clock.advance(milliseconds(1));
    std::string message;
    CHECK(error_code_of([&] { (void)driver->get_ccd_temperature(); }, &message) == AlpacaError::InvalidOperation);
    CHECK(message.find("no reading from the last 10 s") != std::string::npos);
    CHECK_FALSE(in_state());
    clock.advance(seconds(300));
    REQUIRE(clock.wait_for_woken_settled(seconds(2)));
    require_alpaca_error([&] { (void)driver->get_ccd_temperature(); }, AlpacaError::InvalidOperation);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    CHECK(fake.call_count("get_param") == reads);  // the whole exposure read and wrote nothing thermal
    CHECK(fake.call_count("control_temp") == regulation);

    gate.release = true;
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    clock.advance(seconds(1));
    REQUIRE(wait_until([&] { return error_code_of([&] { (void)driver->get_ccd_temperature(); }) == 0; }));
    CHECK(fake.call_count("get_param") > reads);
    CHECK(in_state());
}

TEST_CASE("QHY Camera Driver - the SDK's failed-read value is not a CCDTemperature (#3924)",
          "[qhy][camera][unit][taskclock][issue3924]") {
    namespace qhy = alpacacore::vendor::qhy;
    FakeTaskClock clock;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    LockedQHYSDK sdk(fake);
    std::atomic<bool> fail_reads{true};
    double good = 0.0;
    fake.before_call = [&](const std::string& fn) {
        if (fn != "get_param") return;
        fake.params[qhy::control::CURTEMP] = fail_reads.load() ? qhy::kParamReadError : -12.5;
    };
    WorkerStartGate gate(QHYWorker::Telemetry);
    auto driver = qhy::create_qhy_camera(0, "fake-qhy-0", sdk, gate.hook(), seconds(600), clock);
    TeardownGuard guard{clock, driver, nullptr, &gate};
    std::thread connector([&] { driver->set_connected(true); });
    JoinOnExit join_connector{gate, connector};
    REQUIRE(gate.wait_until_held());
    // The Connect's own read failed.
    CHECK(error_code_of([&] { good = driver->get_ccd_temperature(); }) == AlpacaError::InvalidOperation);
    fail_reads = false;
    gate.release();
    connector.join();
    REQUIRE(wait_until([&] { return error_code_of([&] { good = driver->get_ccd_temperature(); }) == 0; }));
    CHECK(good == Catch::Approx(-12.5));

    fail_reads = true;  // now the poll's read fails
    const int reads = fake.call_count("get_param");
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    clock.advance(seconds(1));
    REQUIRE(wait_until([&] { return fake.call_count("get_param") > reads; }));
    CHECK(wait_until(
        [&] { return error_code_of([&] { good = driver->get_ccd_temperature(); }) == AlpacaError::InvalidOperation; }));
    CHECK(good == Catch::Approx(-12.5));  // no read answered the failed-read value
}

// Issue #1477: ICameraV4 PercentCompleted raises InvalidOperation outside Exposing; CoolerOn raises
// PropertyNotImplemented on a camera without a cooler (CoolerPower always does: CanGetCoolerPower is false).
TEST_CASE("QHY Camera Driver - PercentCompleted only while Exposing", "[qhy][camera][unit]") {
    std::atomic<bool> hold_frame{false};
    std::atomic<bool> in_frame{false};
    std::atomic<bool> release{false};
    auto fake = FakeQHYSDK::with_one_camera();
    fake.before_call = [&](const std::string& fn) {
        if (hold_frame.load() && fn == "get_single_frame") {
            in_frame = true;
            while (!release.load()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    };
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    // Declared after the driver so a failed REQUIRE releases the held frame before the driver joins its worker.
    struct ReleaseOnExit {
        std::atomic<bool>& flag;
        ~ReleaseOnExit() { flag = true; }
    } release_on_exit{release};
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    SECTION("idle before the first exposure") { alpacacore::test::require_percent_completed_unavailable(*driver); }
    SECTION("idle after a completed exposure") {
        driver->start_exposure(0.001, true);
        REQUIRE(wait_until([&]() { return driver->get_image_ready(); }));
        alpacacore::test::require_percent_completed_unavailable(*driver);
    }
    SECTION("idle after a failed exposure") {
        fake.frame_ok = false;
        driver->start_exposure(0.001, true);
        REQUIRE(wait_until([&]() {
            try {
                (void)driver->get_image_ready();
                return false;
            } catch (const alpacacore::AlpacaException&) {
                return true;  // the failed frame is reported, not served
            }
        }));
        alpacacore::test::require_percent_completed_unavailable(*driver);
    }
    SECTION("while exposing") {
        hold_frame = true;
        driver->start_exposure(1.0, true);
        REQUIRE(wait_until([&]() { return in_frame.load(); }));
        alpacacore::test::require_percent_completed_available(*driver);
    }
    release = true;
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - CoolerOn needs the cooler capability", "[qhy][camera][unit]") {
    auto fake = FakeQHYSDK::with_one_camera();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(driver->get_can_set_ccd_temperature());
    alpacacore::test::require_no_cooler_members(*driver);
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - CoolerOn works with the cooler capability", "[qhy][camera][unit]") {
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_can_set_ccd_temperature());
    driver->set_cooler_on(true);
    CHECK(driver->get_cooler_on());
    require_alpaca_error([&] { (void)driver->get_cooler_power(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - repeated CoolerOn keeps one temperature regulation worker", "[qhy][camera][unit]") {
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    LockedQHYSDK sdk(fake);
    int regulation_starts = 0;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, [&](QHYWorker worker) {
        if (worker == QHYWorker::TempControl) ++regulation_starts;
    });

    driver->set_connected(true);
    REQUIRE(driver->get_cooler_on());
    REQUIRE(regulation_starts == 1);

    driver->set_cooler_on(true);
    driver->set_cooler_on(true);
    CHECK(driver->get_cooler_on());
    CHECK(regulation_starts == 1);
}

TEST_CASE("FakeQHYSDK via LockedQHYSDK - SDK version hook does not wait on an in-flight open", "[qhy][camera][unit]") {
    // open-astro#1646: QHYSDKWrapper::get_sdk_version() took the same mutex
    // open_camera() holds for the whole USB open, so configureddevices and
    // DriverInfo stalled behind a connect. This pins the LockedQHYSDK layout
    // (the wrapper itself sits on libqhyccd and has no seam). The camera
    // driver does not override get_device_firmware(), so it is not checked.
    auto fake = make_fake();
    fake.before_call = [](const std::string& fn) {
        if (fn == "open_camera") {
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
        }
    };
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);

    std::thread connector([&] { driver->connect(); });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (fake.call_count("open_camera") < 1 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    REQUIRE(fake.call_count("open_camera") == 1);

    CHECK(alpacacore::test::timed([&] { (void)driver->get_device_sdk_version(); }) < std::chrono::milliseconds(100));

    connector.join();
}

// ── Connected members over the SDK fake ─────────────────────────────────────

TEST_CASE("QHY Camera Driver - Connected capability members report the fake's mono camera", "[qhy][camera][unit]") {
    // Falsified by: get_max_adu returning 255, get_sensor_type returning RGGB, get_image_array_variant
    // returning "Int16", get_exposure_resolution returning 0.001, or get_can_fast_readout returning true.
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);

    CHECK(driver->get_max_adu() == 65535);
    CHECK(driver->get_sensor_type() == alpacacore::SensorType::Monochrome);
    CHECK(driver->get_image_array_variant() == "Int32");
    CHECK(driver->get_exposure_resolution() == 0.000001);
    CHECK_FALSE(driver->get_can_fast_readout());
    CHECK_FALSE(driver->get_can_get_cooler_power());

    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - Connected members the driver does not implement answer 0x400", "[qhy][camera][unit]") {
    // Falsified by: any of these getters returning a value, or throwing another code (a mono camera has no
    // Bayer offsets either).
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);

    const int not_implemented = alpacacore::AlpacaError::PropertyNotImplemented;
    require_alpaca_error([&] { (void)driver->get_fast_readout(); }, not_implemented);
    require_alpaca_error([&] { driver->set_fast_readout(true); }, not_implemented);
    require_alpaca_error([&] { (void)driver->get_gains(); }, not_implemented);
    require_alpaca_error([&] { (void)driver->get_offsets(); }, not_implemented);
    require_alpaca_error([&] { (void)driver->get_bayer_offset_x(); }, not_implemented);
    require_alpaca_error([&] { (void)driver->get_bayer_offset_y(); }, not_implemented);

    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - A colour camera reports RGGB with the offsets its Bayer pattern implies",
          "[qhy][camera][unit]") {
    // Falsified by: get_sensor_type returning Monochrome for a colour camera, or swapping the X and Y
    // rows of the offset table (GBRG and GRBG then trade places).
    struct Row {
        uint32_t pattern;
        int offset_x;
        int offset_y;
    };
    // R position from (0,0): GBRG -> (0,1), GRBG -> (1,0), BGGR -> (1,1), RGGB -> (0,0).
    const Row row = GENERATE(Row{1, 0, 1}, Row{2, 1, 0}, Row{3, 1, 1}, Row{4, 0, 0});
    CAPTURE(row.pattern);

    auto fake = make_fake();
    fake.cameras[0].is_color = true;
    fake.cameras[0].bayer_pattern = row.pattern;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);

    CHECK(driver->get_sensor_type() == alpacacore::SensorType::RGGB);
    CHECK(driver->get_bayer_offset_x() == row.offset_x);
    CHECK(driver->get_bayer_offset_y() == row.offset_y);

    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - Capability members throw NotConnected while disconnected", "[qhy][camera][unit]") {
    // Falsified by: dropping ensure_connected() from get_max_adu, get_sensor_type or either Bayer offset.
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);

    const int not_connected = alpacacore::AlpacaError::NotConnected;
    require_alpaca_error([&] { (void)driver->get_max_adu(); }, not_connected);
    require_alpaca_error([&] { (void)driver->get_sensor_type(); }, not_connected);
    require_alpaca_error([&] { (void)driver->get_bayer_offset_x(); }, not_connected);
    require_alpaca_error([&] { (void)driver->get_bayer_offset_y(); }, not_connected);
}

TEST_CASE("QHY Camera Driver - disconnected requests refuse without waiting for the state lock",
          "[qhy][camera][unit]") {
    using Camera = alpacacore::CameraDriver;
    using namespace std::chrono_literals;
    struct Request {
        const char* name;
        void (*call)(Camera&);
    };
    const Request requests[] = {
        {"BayerOffsetX", [](Camera& c) { (void)c.get_bayer_offset_x(); }},
        {"BayerOffsetY", [](Camera& c) { (void)c.get_bayer_offset_y(); }},
        {"CameraXSize", [](Camera& c) { (void)c.get_camera_x_size(); }},
        {"CameraYSize", [](Camera& c) { (void)c.get_camera_y_size(); }},
        {"CCDTemperature", [](Camera& c) { (void)c.get_ccd_temperature(); }},
        {"CoolerOn read", [](Camera& c) { (void)c.get_cooler_on(); }},
        {"CoolerOn write", [](Camera& c) { c.set_cooler_on(true); }},
        {"ExposureMax", [](Camera& c) { (void)c.get_exposure_max(); }},
        {"ExposureMin", [](Camera& c) { (void)c.get_exposure_min(); }},
        {"Gain", [](Camera& c) { c.set_gain(10); }},
        {"MaxADU", [](Camera& c) { (void)c.get_max_adu(); }},
        {"Offset", [](Camera& c) { c.set_offset(10); }},
        {"PixelSizeX", [](Camera& c) { (void)c.get_pixel_size_x(); }},
        {"PixelSizeY", [](Camera& c) { (void)c.get_pixel_size_y(); }},
        {"ReadoutMode", [](Camera& c) { (void)c.get_readout_mode(); }},
        {"ReadoutModes", [](Camera& c) { (void)c.get_readout_modes(); }},
        {"SensorName", [](Camera& c) { (void)c.get_sensor_name(); }},
        {"SensorType", [](Camera& c) { (void)c.get_sensor_type(); }},
        {"SetCCDTemperature read", [](Camera& c) { (void)c.get_set_ccd_temperature(); }},
        {"SetCCDTemperature write", [](Camera& c) { c.set_set_ccd_temperature(0.0); }},
        {"AbortExposure", [](Camera& c) { c.abort_exposure(); }},
        {"BinX", [](Camera& c) { c.set_bin_x(1); }},
        {"NumX", [](Camera& c) { c.set_num_x(32); }},
        {"StartX", [](Camera& c) { c.set_start_x(0); }},
    };

    alpacacore::test::Latch connect_entry;
    alpacacore::test::Latch disconnect_gate;
    alpacacore::test::CaseLogSink hold_transition(
        alpacacore::logging::LogLevel::Trace, [&](auto, std::string_view message) {
            if (message == "run_connection_task: entry connect=true") {
                connect_entry.block();
            } else if (message == "record_disconnect_if_connect_in_flight: recording, connected_now=false") {
                // The camera holds its state lock while processing this event.
                disconnect_gate.block();
            }
        });
    auto fake = make_fake();
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", fake);
    driver->connect();
    REQUIRE(connect_entry.wait_entered());
    auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });
    REQUIRE(disconnect_gate.wait_entered());

    auto reader = std::async(std::launch::async, [&] {
        std::vector<std::pair<const char*, int>> errors;
        for (const auto& request : requests) {
            errors.emplace_back(request.name, worker_code_of([&] { request.call(*driver); }));
        }
        for (const auto& member : alpacacore::test::camera_static_reads(*driver)) {
            errors.emplace_back(member.name, worker_code_of(member.read));
        }
        return errors;
    });
    const bool refused_before_unlock = reader.wait_for(150ms) == std::future_status::ready;
    disconnect_gate.release();
    connect_entry.release();
    disconnect.get();
    const auto errors = reader.get();

    CHECK(refused_before_unlock);
    for (const auto& [name, error] : errors) {
        CAPTURE(name);
        CHECK(error == AlpacaError::NotConnected);
    }
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }));
    CHECK(fake.call_count("open_camera") == 0);
}

// Issue #2259: a StartExposure of 0 s (a bias frame) runs at ExposureMin, as on every other camera. QHY wrote 0 us
// to the SDK. FakeQHYSDK's exposure range starts at 100 us.
TEST_CASE("QHY Camera Driver - StartExposure below ExposureMin runs at the minimum", "[qhy][camera][unit][fakesdk]") {
    auto fake = make_fake();
    fake.read_directly = true;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_exposure_min() == Catch::Approx(0.0001));
    driver->start_exposure(0.0, true);
    driver->abort_exposure();  // joins the worker before the fake's params are read
    driver->set_connected(false);
    CHECK(fake.params[alpacacore::vendor::qhy::control::EXPOSURE] == Catch::Approx(100.0));
}

// Issue #2259: the StartExposure floor is the ExposureMin the driver reports, also when the SDK range reads a
// minimum of 0 or the EXPOSURE control is not listed (ExposureMin = 1 us). A floor at the raw range minimum wrote
// 0 us for a 0 s bias frame on those cameras.
TEST_CASE("QHY Camera Driver - StartExposure(0) never writes 0 us when the SDK range has no minimum",
          "[qhy][camera][unit][fakesdk]") {
    auto fake = make_fake();
    fake.read_directly = true;
    if (GENERATE(false, true)) {
        fake.param_ranges[alpacacore::vendor::qhy::control::EXPOSURE].min = 0.0;
    } else {
        fake.param_ranges[alpacacore::vendor::qhy::control::EXPOSURE].available = false;
        fake.controls_available.erase(alpacacore::vendor::qhy::control::EXPOSURE);
    }
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_exposure_min() == Catch::Approx(0.000001));
    driver->start_exposure(0.0, true);
    driver->abort_exposure();  // joins the worker before the fake's params are read
    driver->set_connected(false);
    CHECK(fake.params[alpacacore::vendor::qhy::control::EXPOSURE] == Catch::Approx(1.0));
}

// ---------------------------------------------------------------------------
// Line coverage of the camera driver (#2887): one case per path no other case ran.
// ---------------------------------------------------------------------------

TEST_CASE("QHY Camera Driver - UniqueID names the configured camera id", "[qhy][camera][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(2, "fake-qhy-0", sdk);
    CHECK(driver->get_unique_id() == "QHY_fake-qhy-0");
}

TEST_CASE("QHY Camera Driver - PulseGuide West reaches the SDK as its own WEST code", "[qhy][camera][unit]") {
    FakeTaskClock clock;  // the pulse does not end on time: only the body clears it
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);

    driver->pulse_guide(3, 10);
    REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }));
    CHECK(fake.last_guide_direction == alpacacore::vendor::qhy::guide_direction::WEST);
}

TEST_CASE("QHY Camera Driver - PulseGuide refuses a camera with no guide port, a bad direction and a zero duration",
          "[qhy][camera][unit]") {
    auto no_port = make_fake();
    no_port.cameras[0].has_st4_port = false;
    LockedQHYSDK no_port_sdk(no_port);
    auto portless = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", no_port_sdk);
    alpacacore::test::check_portless_camera_pulse_guide(*portless);
    require_alpaca_error([&] { portless->pulse_guide(0, 10); }, AlpacaError::NotImplemented);
    portless->set_connected(false);

    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(1, "fake-qhy-0", sdk);
    driver->set_connected(true);
    require_alpaca_error([&] { driver->pulse_guide(4, 10); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->pulse_guide(0, 0); }, AlpacaError::InvalidValue);
    CHECK(fake.call_count("guide") == 0);
    CHECK(no_port.call_count("guide") == 0);
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - IsPulseGuiding without a guide port is not implemented", "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.cameras[0].has_st4_port = false;
    LockedQHYSDK sdk(fake);
    auto camera = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    alpacacore::test::check_is_pulse_guiding_without_port(*camera);
}

// #3591: a failed guide call ends IsPulseGuiding with its failure (the ASCOM async FAQ), not with false: the next
// PulseGuide clears it, and a Disconnect does too.
TEST_CASE("QHY Camera Driver - a guide call that throws, std or not, ends IsPulseGuiding with its failure",
          "[qhy][camera][unit][issue3591]") {
    FakeTaskClock clock;  // the pulse does not end on time: only the body clears it
    auto fake = make_fake();
    fake.throw_from.insert("guide");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);
    const auto pulse_error = [&] { return error_code_of([&] { (void)driver->get_is_pulse_guiding(); }); };

    driver->pulse_guide(0, 10);
    CHECK(wait_until([&] { return pulse_error() == AlpacaError::DriverException; }));
    REQUIRE(fake.call_count("guide") == 1);
    CHECK_THROWS_WITH(driver->get_is_pulse_guiding(), Catch::Matchers::ContainsSubstring("injected failure in guide"));
    CHECK(driver->get_connected());  // the camera is still listed: no loss

    // No body is inside the fake now; the hook throws a plain std::exception, which is not an AlpacaException.
    fake.throw_from.erase("guide");
    fake.before_call = [](const std::string& fn) {
        if (fn == "guide") throw std::runtime_error("plain std failure in guide");
    };
    driver->pulse_guide(1, 10);
    CHECK(wait_until([&] { return pulse_error() == AlpacaError::DriverException; }));
    CHECK(fake.call_count("guide") == 2);
    CHECK_THROWS_WITH(driver->get_is_pulse_guiding(), Catch::Matchers::ContainsSubstring("plain std failure in guide"));
    CHECK(driver->get_connected());

    // Then a non-std one.
    fake.before_call = [](const std::string& fn) {
        if (fn == "guide") throw 7;
    };
    driver->pulse_guide(0, 10);
    CHECK(wait_until([&] {
        std::string message;
        return error_code_of([&] { (void)driver->get_is_pulse_guiding(); }, &message) == AlpacaError::DriverException &&
               message.find("non-std exception") != std::string::npos;
    }));
    CHECK(fake.call_count("guide") == 3);

    // A pulse that succeeds replaces the kept failure.
    fake.before_call = nullptr;
    driver->pulse_guide(2, 10);
    CHECK(wait_until([&] { return pulse_error() == 0 && !driver->get_is_pulse_guiding(); }));
    CHECK(fake.call_count("guide") == 4);
    disconnect_stepping(clock, *driver);
}

TEST_CASE("QHY Camera Driver - a refused pulse thread with nothing older guiding puts IsPulseGuiding back down",
          "[qhy][camera][unit]") {
    FakeTaskClock clock;
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    // The first pulse's thread starts; every later one is refused.
    std::atomic<int> spawns{0};
    alpacacore::vendor::qhy::seams_for_testing(*driver).pulse_spawn.set([&spawns](std::function<void()> body) {
        if (spawns.fetch_add(1) > 0) {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        }
        return std::thread(std::move(body));
    });
    driver->set_connected(true);
    // The first pulse's guide call returns at once: nothing older is guiding.
    driver->pulse_guide(0, 500);
    REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }));

    require_alpaca_error([&] { driver->pulse_guide(1, 500); }, AlpacaError::DriverException);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK(fake.call_count("guide") == 1);
}

TEST_CASE("QHY Camera Driver - SubExposureDuration is not implemented while connected", "[qhy][camera][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    require_alpaca_error([&] { (void)driver->get_sub_exposure_duration(); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { driver->set_sub_exposure_duration(1.0); }, AlpacaError::NotImplemented);
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - SetCCDTemperature reads back on a cooled camera and is not implemented without one",
          "[qhy][camera][unit]") {
    {
        auto fake = make_fake();  // no TEC
        LockedQHYSDK sdk(fake);
        auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
        driver->set_connected(true);
        require_alpaca_error([&] { (void)driver->get_set_ccd_temperature(); }, AlpacaError::PropertyNotImplemented);
        require_alpaca_error([&] { driver->set_set_ccd_temperature(-10.0); }, AlpacaError::PropertyNotImplemented);
        driver->set_connected(false);
    }
    FakeTaskClock clock;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);
    driver->set_set_ccd_temperature(-12.5);
    CHECK(driver->get_set_ccd_temperature() == -12.5);
}

TEST_CASE("QHY Camera Driver - a dark frame closes the mechanical shutter", "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.controls_available.insert(alpacacore::vendor::qhy::control::MECHANICALSHUTTER);
    fake.read_directly = true;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);

    driver->start_exposure(0.001, false);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    CHECK(fake.params[alpacacore::vendor::qhy::control::MECHANICALSHUTTER] == 1.0);  // 1 = closed
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - ExposureMax is an hour when the SDK has no exposure control", "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.param_ranges.erase(alpacacore::vendor::qhy::control::EXPOSURE);
    fake.controls_available.erase(alpacacore::vendor::qhy::control::EXPOSURE);
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    CHECK(driver->get_exposure_max() == 3600.0);
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - an Offset past the SDK's range is InvalidValue and writes nothing",
          "[qhy][camera][unit]") {
    auto fake = make_fake();  // offset range 0..255
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    const int writes = fake.call_count("set_param");
    require_alpaca_error([&] { driver->set_offset(256); }, AlpacaError::InvalidValue);
    CHECK(fake.call_count("set_param") == writes);
    CHECK(driver->get_offset() == 20);
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - a camera with no binning control reports MaxBin 1", "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.controls_available.erase(alpacacore::vendor::qhy::control::BIN1X1);
    fake.controls_available.erase(alpacacore::vendor::qhy::control::BIN2X2);
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    CHECK(driver->get_max_bin_x() == 1);
    CHECK(driver->get_max_bin_y() == 1);
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - a failed 1x1 capability query keeps MaxBin unavailable", "[qhy][camera][unit]") {
    struct UnreadableBin1SDK : LockedQHYSDK {
        using LockedQHYSDK::LockedQHYSDK;
        bool is_control_available(const std::string& id, int control) override {
            if (control == alpacacore::vendor::qhy::control::BIN1X1) {
                throw alpacacore::AlpacaException("1x1 capability read failed", AlpacaError::DriverException);
            }
            return LockedQHYSDK::is_control_available(id, control);
        }
    };
    auto fake = make_fake();
    fake.controls_available.erase(alpacacore::vendor::qhy::control::BIN2X2);
    UnreadableBin1SDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_max_bin_x(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)driver->get_max_bin_y(); }, AlpacaError::DriverException);
}

TEST_CASE("QHY Camera Driver - a bin under MaxBin that the SDK lacks is InvalidValue", "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.controls_available.insert(alpacacore::vendor::qhy::control::BIN4X4);  // 1, 2 and 4: no 3x3
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_max_bin_x() == 4);

    require_alpaca_error([&] { driver->set_bin_x(3); }, AlpacaError::InvalidValue);
    CHECK(driver->get_bin_x() == 1);
    CHECK(fake.call_count("set_bin_mode") == 1);  // the connect's only
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - a bin the SDK refuses to apply leaves the binning as it was", "[qhy][camera][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    const int width = driver->get_num_x();

    fake.fail_from("set_bin_mode");
    CHECK(error_code_of([&] { driver->set_bin_x(2); }) == AlpacaError::DriverException);  // not success (#3527)
    fake.clear_fail_from();
    CHECK(driver->get_bin_x() == 1);
    CHECK(driver->get_bin_y() == 1);
    CHECK(driver->get_num_x() == width);
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - with MaxBin unread after a mode change, the SDK query refuses a bin past 4x4",
          "[qhy][camera][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);

    fake.fail_from("is_control_available");  // the mode change's MaxBin refresh fails
    driver->set_readout_mode(1);
    fake.clear_fail_from();
    require_alpaca_error([&] { (void)driver->get_max_bin_x(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { driver->set_bin_x(5); }, AlpacaError::InvalidValue);
    CHECK(driver->get_bin_x() == 1);
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - a readout mode change goes on when a gain, offset, bin or ROI restore fails",
          "[qhy][camera][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->set_gain(30);  // the explicit values a mode change restores
    driver->set_offset(40);

    fake.fail_from("set_param");
    driver->set_readout_mode(1);
    CHECK(driver->get_readout_mode() == 1);
    fake.fail_from("set_bin_mode");
    driver->set_readout_mode(0);
    CHECK(driver->get_readout_mode() == 0);
    fake.fail_from("set_resolution");
    driver->set_readout_mode(1);
    CHECK(driver->get_readout_mode() == 1);
    fake.clear_fail_from();
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - readout modes the SDK cannot list read as Normal", "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.fail_from("get_num_readout_modes");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    CHECK(driver->get_readout_modes() == std::vector<std::string>{"Normal"});
    fake.clear_fail_from();
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - a camera whose SDK id is empty starts no worker and refuses a mode change",
          "[qhy][camera][unit]") {
    auto fake = FakeQHYSDK::with_one_cooled_camera("");
    LockedQHYSDK sdk(fake);
    int worker_starts = 0;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "", sdk, [&](QHYWorker worker) {
        if (worker == QHYWorker::Telemetry || worker == QHYWorker::TempControl) ++worker_starts;
    });
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(worker_starts == 0);
    const int mode_writes = fake.call_count("set_readout_mode");

    require_alpaca_error([&] { driver->set_readout_mode(1); }, AlpacaError::NotConnected);
    CHECK(fake.call_count("control_temp") == 0);
    CHECK(fake.call_count("set_readout_mode") == mode_writes);

    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("close_camera") == 0);
}

TEST_CASE("QHY Camera Driver - a close that fails during Disconnect still disconnects", "[qhy][camera][unit]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    fake.throw_from.insert("close_camera");
    REQUIRE_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("close_camera") == 1);
    fake.throw_from.clear();
}

TEST_CASE("QHY Camera Driver - a failed connect whose rollback close also fails reports the connect's error",
          "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.throw_from = {"init_camera", "close_camera"};
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    std::string message;
    CHECK(error_code_of([&] { driver->set_connected(true); }, &message) == AlpacaError::DriverException);
    CHECK(message == "fake: injected failure in init_camera");
    CHECK(fake.call_count("close_camera") == 1);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("QHY Camera Driver - destroying a connected camera whose disconnect throws does not throw",
          "[qhy][camera][unit]") {
    // The disconnect catches the close's failure; its warning can throw, through the sink.
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        alpacacore::logging::LogLevel level = alpacacore::logging::get_log_level();
        ~SinkGuard() {
            alpacacore::logging::set_log_sink(previous);
            alpacacore::logging::set_log_level(level);
        }
    } sink_guard;
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    fake.throw_from.insert("close_camera");

    std::vector<std::string> warnings;
    alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Warn);
    alpacacore::logging::set_log_sink([&](alpacacore::logging::LogLevel, std::string_view, std::string_view message) {
        if (message.find("close_camera failed during disconnect") != std::string_view::npos) {
            throw std::runtime_error("the sink refused the line");
        }
        warnings.emplace_back(message);
    });
    REQUIRE_NOTHROW(driver.reset());
    CHECK(std::find(warnings.begin(), warnings.end(), "Error during destruction: the sink refused the line") !=
          warnings.end());
}

TEST_CASE("QHY Camera Driver - AbortExposure goes on when the SDK cancel fails", "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    // The frame call blocks until the cancel arrives; the cancel then fails.
    fake.before_call = [&](const std::string& fn) {
        if (fn == "get_single_frame") {
            gate.hold();
        } else if (fn == "cancel_exposure") {
            gate.release = true;
        }
    };
    fake.fail_from("cancel_exposure");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver, &gate};
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));

    REQUIRE_NOTHROW(driver->abort_exposure());
    CHECK(fake.call_count("cancel_exposure") >= 1);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());
    fake.clear_fail_from();
}

TEST_CASE("QHY Camera Driver - a start_single_frame that throws fails the exposure with its own text",
          "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.fail_from("start_single_frame");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);

    driver->start_exposure(0.001, true);
    std::string message;
    REQUIRE(wait_until([&] { return error_code_of([&] { (void)driver->get_image_ready(); }, &message) != 0; }));
    CHECK(message.find("could not start the exposure") != std::string::npos);
    CHECK(fake.call_count("get_single_frame") == 0);
    fake.clear_fail_from();
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - a failed buffer-size query cancels the armed exposure before readout",
          "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.read_directly = true;
    fake.frame_ok = false;
    fake.fail_from("get_mem_length");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);

    driver->start_exposure(0.05, true);
    std::string message;
    REQUIRE(wait_until([&] {
        return error_code_of([&] { (void)driver->get_image_ready(); }, &message) == AlpacaError::DriverException;
    }));
    CHECK(message == "The camera reported no frame buffer for the exposure");
    CHECK(fake.call_count("start_single_frame") == 1);
    CHECK(fake.call_count("cancel_exposure") == 1);
    CHECK(fake.call_count("get_single_frame") == 0);
}

TEST_CASE("QHY Camera Driver - AbortExposure in the pre-download settle cancels the SDK exposure and downloads nothing",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    auto fake = make_fake();  // read_directly false: the body settles 1 s on the clock first
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    // The uncooled USB check waits on the clock too (#3897).
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, seconds(5)));
    driver->start_exposure(0.05, true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));

    driver->abort_exposure();
    // AbortExposure's, then the stopped settle's; cancel() does not join (#3332), so the body's comes on its thread.
    CHECK(wait_until([&] { return fake.call_count("cancel_exposure") == 2; }));
    CHECK(fake.call_count("get_single_frame") == 0);
    CHECK_FALSE(driver->get_image_ready());
}

TEST_CASE("QHY Camera Driver - an exposure-remaining poll that throws falls through to the frame call",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;  // never advanced, so the exposure cannot end before the first poll
    auto fake = make_fake();
    fake.read_directly = true;
    fake.fail_from("get_exposure_remaining");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);

    driver->start_exposure(0.001, true);
    CHECK(wait_until([&] { return driver->get_image_ready(); }));
    CHECK(fake.call_count("get_exposure_remaining") == 1);
    fake.clear_fail_from();
    disconnect_stepping(clock, *driver);
}

TEST_CASE("QHY Camera Driver - an exposure the watchdog took before its slow-mode extension is cancelled, not read",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;
    gate.arm(fake, "get_mem_length");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, {}, seconds(1), clock);
    TeardownGuard teardown{clock, driver, &gate};
    driver->set_connected(true);
    driver->set_readout_mode(1);  // a slow mode: the body extends its deadline after GetMemLength
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));

    clock.advance(seconds(3));  // past the 1 s exposure + 1 s margin
    REQUIRE(error_code_of([&] { (void)driver->get_image_ready(); }) == AlpacaError::DriverException);
    gate.release = true;
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
    CHECK(fake.call_count("get_single_frame") == 0);
    CHECK(fake.call_count("cancel_exposure") >= 1);
}

TEST_CASE("QHY Camera Driver - a frame wider or taller than an int is refused", "[qhy][camera][unit]") {
    const auto int_limit = static_cast<uint32_t>(std::numeric_limits<int>::max());
    const bool exceeds_int = GENERATE(false, true);
    const bool wide_frame = GENERATE(false, true);
    const uint32_t dimension = int_limit + (exceeds_int ? 1U : 0U);
    CAPTURE(dimension, wide_frame);
    auto fake = make_fake();
    fake.read_directly = true;
    fake.frame_width = wide_frame ? dimension : 1U;
    fake.frame_height = wide_frame ? 1U : dimension;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);

    driver->start_exposure(0.001, true);
    std::string message;
    REQUIRE(wait_until([&] { return error_code_of([&] { (void)driver->get_image_ready(); }, &message) != 0; }));
    CHECK(message == (exceeds_int ? "Camera returned invalid image data: frame dimensions overflow the buffer size"
                                  : "Camera returned invalid image data: frame exceeds reported buffer capacity"));
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - with no chip info and no frame size StartExposure is InvalidValue",
          "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.chip_info_available = false;
    fake.read_directly = true;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_num_x() == 0);

    require_alpaca_error([&] { driver->start_exposure(0.001, true); }, AlpacaError::InvalidValue);
    CHECK(fake.call_count("start_single_frame") == 0);

    fake.chip_info_available = true;
    driver->set_readout_mode(1);
    REQUIRE(driver->get_num_x() > 0);
    REQUIRE(driver->get_num_y() > 0);
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - readout mode reporting one zero frame axis cannot start exposure",
          "[qhy][camera][unit]") {
    const bool zero_width = GENERATE(false, true);
    CAPTURE(zero_width);
    auto fake = make_fake();
    fake.chip_info_available = false;
    fake.read_directly = true;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);

    fake.chip_info_available = true;
    auto& camera = fake.cameras.front();
    camera.max_width = zero_width ? 0 : 64;
    camera.max_height = zero_width ? 48 : 0;
    driver->set_readout_mode(1);
    REQUIRE(driver->get_num_x() == (zero_width ? 0 : 64));
    REQUIRE(driver->get_num_y() == (zero_width ? 48 : 0));
    const int resolutions = fake.call_count("set_resolution");

    require_alpaca_error([&] { driver->start_exposure(0.001, true); }, AlpacaError::InvalidValue);
    CHECK(fake.call_count("set_resolution") == resolutions);
    CHECK(fake.call_count("start_single_frame") == 0);
}

TEST_CASE("QHY Camera Driver - a regulation call that throws is retried on the next cycle",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    fake.fail_from("control_temp");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);  // CoolerOn defaults on: regulation starts
    REQUIRE(wait_until([&] { return fake.call_count("control_temp") == 1; }));

    pump_until(clock, [&] { return fake.call_count("control_temp") >= 2; }, milliseconds(10));
    CHECK(fake.call_count("control_temp") >= 2);
    CHECK(driver->get_cooler_on());
    fake.clear_fail_from();
}

TEST_CASE("QHY Camera Driver - a refused telemetry thread leaves the camera connected", "[qhy][camera][unit]") {
    FakeTaskClock clock;
    QhyLogCapture logs;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    alpacacore::vendor::qhy::seams_for_testing(*driver).telemetry_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });

    REQUIRE_NOTHROW(driver->set_connected(true));
    CHECK(driver->get_connected());
    CHECK_FALSE(logs.find("Failed to start telemetry").empty());
}

TEST_CASE("QHY Camera Driver - a std::exception from the cooler OFF body is logged and releases the cleanup",
          "[qhy][camera][unit][cooler-exception]") {
    FakeTaskClock clock;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    CoolerReviewSDK sdk(fake);
    QhyLogCapture logs;
    std::atomic<bool> throw_once{true};
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(
        0, "fake-qhy-0", sdk,
        [&](QHYWorker worker) {
            if (worker == QHYWorker::CoolerOff && throw_once.exchange(false)) {
                throw std::runtime_error("the OFF start was refused");
            }
        },
        seconds(60), clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);
    driver->set_cooler_on(false);
    pump_until(clock, [&] { return !sdk.off_running->load(); });
    REQUIRE_FALSE(sdk.off_running->load());
    CHECK(logs.find("Cooler OFF cleanup failed") == "Cooler OFF cleanup failed: the OFF start was refused");
    CHECK(sdk.pwm_off_writes.load() == 0);
}

TEST_CASE("QHY Camera Driver - a reconnect to fewer readout modes while ReadoutMode waits for I/O is InvalidValue",
          "[qhy][camera][unit]") {
    // The setter checks the index under the state lock, then waits for the configuration I/O lock. The hook runs
    // in that window: a disconnect and a reconnect to the same camera, now reporting one mode, land there, so the
    // check under the I/O lock meets the shorter list.
    auto fake = make_fake();  // two modes
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_readout_modes().size() == 2);
    bool ran = false;
    alpacacore::vendor::qhy::seams_for_testing(*driver).readout_mode_io_wait.set([&] {
        if (ran) return;
        ran = true;
        driver->set_connected(false);
        fake.readout_modes = {"Full Resolution"};
        driver->set_connected(true);
    });

    require_alpaca_error([&] { driver->set_readout_mode(1); }, AlpacaError::InvalidValue);
    CHECK(ran);
    CHECK(driver->get_readout_modes().size() == 1);
    CHECK(driver->get_readout_mode() == 0);
    CHECK(fake.call_count("set_readout_mode") == 1);  // the first Connect's; the refused write sent none
    alpacacore::vendor::qhy::seams_for_testing(*driver).readout_mode_io_wait.set(nullptr);
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - a telemetry start queued behind a stale one gives up when its connection is gone",
          "[qhy][camera][unit]") {
    // Connection 1's telemetry start is held inside its start (slot_start_mutex_ held). A disconnect, then
    // connection 2, whose start queues behind it; a second disconnect ends connection 2 before the held start is
    // released. Connection 2's start then finds no connection and starts nothing: only one start reaches the hook.
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    LockedQHYSDK sdk(fake);
    WorkerStartGate gate(QHYWorker::Telemetry);
    std::atomic<int> telemetry_starts{0};
    auto gate_hook = gate.hook();
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(
        0, "fake-qhy-0", sdk,
        [&](QHYWorker worker) {
            if (worker == QHYWorker::Telemetry) ++telemetry_starts;
            gate_hook(worker);
        },
        seconds(60), alpacacore::util::default_task_clock());

    std::thread connector([&]() { driver->set_connected(true); });
    JoinOnExit join_connector{gate, connector};
    REQUIRE(gate.wait_until_held());
    driver->set_connected(false);
    std::thread reconnector([&]() { driver->set_connected(true); });
    JoinOnExit join_reconnector{gate, reconnector};
    REQUIRE(wait_until([&] { return driver->get_connected(); }));  // connection 2 published; its start waits
    driver->set_connected(false);
    gate.release();
    connector.join();
    reconnector.join();

    CHECK_FALSE(driver->get_connected());
    CHECK(telemetry_starts.load() == 1);
}

// --- Decision 0009: a pulled camera is a lost link (issue #3254) ----------------------------------------------------

TEST_CASE("QHY Camera Driver - a removal code on a device call is a lost link; the next Connect clears it (#3254)",
          "[qhy][camera][unit][link][issue3254]") {
    using alpacacore::vendor::qhy::consume_link_lost_at_for_testing;
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(consume_link_lost_at_for_testing(*driver).has_value());

    // A finished exposure leaves no body to close the handle for a later loss.
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));

    fake.remove_now("set_param");
    const std::string reason = not_connected_text([&] { driver->set_gain(5); });
    CHECK(reason.find("0xfffffffd") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    CHECK(driver->get_link_fault() == reason);
    CHECK(not_connected_text([&] { (void)driver->get_camera_state(); }) == reason);
    CHECK(fake.ref_count("fake-qhy-0") == 0);  // the dead handle is closed at the loss
    alpacacore::test::check_camera_static_reads_not_connected(*driver);

    (void)not_connected_text([&] { driver->set_gain(5); });
    CHECK(consume_link_lost_at_for_testing(*driver).has_value());  // stamped once, by the first call
    CHECK_FALSE(consume_link_lost_at_for_testing(*driver).has_value());

    fake.remove_now("");
    driver->set_connected(true);  // the relink reopens the camera and clears the reason
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(fake.ref_count("fake-qhy-0") == 1);
    driver->set_connected(false);
    CHECK(fake.ref_count("fake-qhy-0") == 0);
}

TEST_CASE("QHY Camera Driver - a Disconnect of a lost camera completes and drops the reason (#3254)",
          "[qhy][camera][unit][link][issue3254]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    fake.remove_from.insert("set_param");
    (void)not_connected_text([&] { driver->set_gain(5); });
    REQUIRE_FALSE(driver->get_link_fault().empty());

    CHECK_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(fake.ref_count("fake-qhy-0") == 0);
}

TEST_CASE("QHY Camera Driver - a bare pull on an idle cooled camera is found by the telemetry poll (#3254)",
          "[qhy][camera][unit][link][issue3254][taskclock]") {
    using alpacacore::vendor::qhy::consume_link_lost_at_for_testing;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    FakeTaskClock clock;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));  // both workers wait out their 1 s step

    // Every call fails with the generic error and the camera leaves the list. The CURTEMP support query answers false
    // and the regulation step returns, as the real wrapper does (#3527), so only the poll's false answer finds it.
    fake.set_pulled(true);
    clock.advance(seconds(1));
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, std::chrono::seconds(5)));
    CHECK(driver->get_link_fault().find("no longer listed") != std::string::npos);
    CHECK(driver->get_device_state().empty());
    CHECK(consume_link_lost_at_for_testing(*driver).has_value());
    // Connected reads false before the telemetry thread closes the dead handle, so wait for the close.
    REQUIRE(wait_until([&] { return fake.call_count("close_camera") > 0; }, std::chrono::seconds(5)));
    (void)sdk.is_camera_listed("fake-qhy-0");  // queued behind the close, so the close has finished (#4223)
    CHECK(fake.ref_count("fake-qhy-0") == 0);
    // The poll ended with the link: nothing asks the closed handle again before a Connect.
    const int asked = fake.call_count("is_control_available");
    for (int poll = 0; poll < 3; ++poll) {
        clock.advance(seconds(1));
        REQUIRE(clock.wait_for_woken_settled(std::chrono::milliseconds(2000)));
    }
    CHECK(fake.call_count("is_control_available") == asked);
    fake.set_pulled(false);
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
    CHECK(fake.ref_count("fake-qhy-0") == 0);
}

TEST_CASE("QHY Camera Driver - a generic error from a camera that is still listed is not a lost link (#3254)",
          "[qhy][camera][unit][link][issue3254]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    fake.frame_ok = false;
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return error_code_of([&] { (void)driver->get_image_ready(); }) != 0; }));
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// A pull during an exposure: the poll of the exposure-remaining and the buffer size fail with the generic error, the
// camera has left the list, and the loss fails the exposure with its reason. The body is still in the SDK when the
// loss is found, so it closes the open itself when it ends (#3528), and the relink joins it and opens again.
TEST_CASE("QHY Camera Driver - a pull during an exposure fails it and the relink joins the body (#3254)",
          "[qhy][camera][unit][link][issue3254]") {
    auto fake = make_fake();
    fake.exposure_remaining = 1'000'000;  // the exposure poll keeps polling until the SDK fails
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->start_exposure(30.0, true);
    REQUIRE(wait_until([&] { return fake.call_count("get_exposure_remaining") > 0; }));

    fake.set_pulled(true);
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, std::chrono::seconds(5)));
    CHECK(driver->get_link_fault().find("no longer listed") != std::string::npos);
    CHECK(not_connected_text([&] { (void)driver->get_image_ready(); }) == driver->get_link_fault());

    fake.set_pulled(false);
    driver->set_connected(true);  // joins the failed body (which already closed the old open), reopens
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(fake.ref_count("fake-qhy-0") == 1);
    CHECK_FALSE(driver->get_image_ready());  // the loss failure went with the joined body
    driver->set_connected(false);
    CHECK(fake.ref_count("fake-qhy-0") == 0);
}

// #3528: the exposure body finds the pull while it is inside the SDK, so the loss leaves the open to the body, which
// closes it after its last SDK call (the cancel that follows the failed buffer size), with no Connect or Disconnect.
// The paired wheel's Connect after a replug then opens a fresh handle instead of reusing the dead one.
TEST_CASE("QHY Camera Driver - a pull during an exposure closes the dead handle when the body ends (#3528)",
          "[qhy][camera][unit][link][issue3528]") {
    std::mutex order_mutex;
    std::vector<std::string> order;  // cancel_exposure and close_camera, in call order
    auto fake = make_fake();
    fake.exposure_remaining = 1'000'000;  // the exposure poll keeps polling until the SDK fails
    fake.before_call = [&](const std::string& fn) {
        if (fn == "cancel_exposure" || fn == "close_camera") {
            std::lock_guard<std::mutex> lock(order_mutex);
            order.push_back(fn);
        }
    };
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->start_exposure(30.0, true);
    REQUIRE(wait_until([&] { return fake.call_count("get_exposure_remaining") > 0; }));

    fake.set_pulled(true);
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, std::chrono::seconds(5)));
    REQUIRE(wait_until([&] { return fake.call_count("close_camera") > 0; }, std::chrono::seconds(5)));
    (void)sdk.is_camera_listed("fake-qhy-0");  // a locked forward: queued behind the close, so the close has finished
    CHECK(fake.ref_count("fake-qhy-0") == 0);
    {
        std::lock_guard<std::mutex> lock(order_mutex);
        CHECK(order == std::vector<std::string>{"cancel_exposure", "close_camera"});  // never under the body's cancel
    }

    fake.set_pulled(false);
    driver->set_connected(false);
    CHECK(fake.call_count("close_camera") == 1);  // the Disconnect closes nothing again
    CHECK(fake.underflow_closes == 0);
    fake.before_call = nullptr;
}

// #3528: the close at the end of the body is the camera's one release, so a second owner of the handle (the paired
// wheel) keeps its count, also when a Disconnect waits in its join for the body that holds the open. The racing run
// holds the body in its cancel after the loss; LockedQHYSDK queues every cancel on one mutex, which would hold the
// Disconnect's cancel too, so that run gives the driver the fake itself: while the body is held the Disconnect's
// cancel is the only other call, and the rest of the Disconnect waits in its join.
TEST_CASE("QHY Camera Driver - a pull during an exposure keeps a second owner's count, a racing Disconnect too (#3528)",
          "[qhy][camera][unit][link][issue3528]") {
    for (const bool racing_disconnect : {false, true}) {
        INFO("racing Disconnect: " << racing_disconnect);
        auto fake = make_fake();
        fake.exposure_remaining = 1'000'000;
        SdkGate gate;  // holds the body in its cancel after the failed buffer size
        gate.armed = racing_disconnect;
        gate.arm(fake, "cancel_exposure");
        alpacacore::test::Latch disconnect_parked;
        LockedQHYSDK locked(fake);
        alpacacore::vendor::qhy::QHYSDK& sdk = racing_disconnect
                                                   ? static_cast<alpacacore::vendor::qhy::QHYSDK&>(fake)
                                                   : static_cast<alpacacore::vendor::qhy::QHYSDK&>(locked);
        auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
        driver->set_connected(true);
        sdk.open_camera("fake-qhy-0");  // the paired wheel's open
        REQUIRE(fake.ref_count("fake-qhy-0") == 2);
        driver->start_exposure(30.0, true);
        REQUIRE(wait_until([&] { return fake.call_count("get_exposure_remaining") > 0; }));

        fake.set_pulled(true);
        if (racing_disconnect) {
            const bool held = wait_until([&] { return gate.entered.load(); }, std::chrono::seconds(5));
            gate.armed = false;  // the Disconnect's own cancel goes through
            if (!held) gate.release = true;
            REQUIRE(held);
            CHECK_FALSE(driver->get_connected());  // the loss is latched before the body's cancel
            alpacacore::vendor::qhy::seams_for_testing(*driver).disconnect_stop.set([&] { disconnect_parked.block(); });
            std::thread disconnector([&] { driver->set_connected(false); });
            const bool parked = disconnect_parked.wait_entered();
            disconnect_parked.release();  // on to the join, which waits for the held body
            gate.release = true;
            disconnector.join();
            REQUIRE(parked);
            alpacacore::vendor::qhy::seams_for_testing(*driver).disconnect_stop.set({});
        } else {
            REQUIRE(wait_until([&] { return fake.call_count("close_camera") > 0; }, std::chrono::seconds(5)));
            (void)sdk.is_camera_listed("fake-qhy-0");  // queued behind the close
            CHECK(fake.ref_count("fake-qhy-0") == 1);
            driver->set_connected(false);
        }
        CHECK(fake.ref_count("fake-qhy-0") == 1);
        CHECK(fake.call_count("close_camera") == 1);
        CHECK(fake.underflow_closes == 0);

        fake.set_pulled(false);
        sdk.close_camera("fake-qhy-0");  // the wheel's own release
        CHECK(fake.ref_count("fake-qhy-0") == 0);
        fake.before_call = nullptr;
    }
}

// #3528: a loss another call finds during an exposure (a guide pulse, here a removal code) takes the same path: the
// body still holds the open, and closes it when it ends.
TEST_CASE(
    "QHY Camera Driver - a loss a guide pulse finds during an exposure closes the handle when the body ends "
    "(#3528)",
    "[qhy][camera][unit][link][issue3528]") {
    auto fake = make_fake();
    fake.exposure_remaining = 1'000'000;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->start_exposure(30.0, true);
    REQUIRE(wait_until([&] { return fake.call_count("get_exposure_remaining") > 0; }));

    fake.remove_now("guide");
    driver->pulse_guide(0, 10);
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, std::chrono::seconds(5)));
    CHECK(driver->get_link_fault().find("guide") != std::string::npos);
    REQUIRE(wait_until([&] { return fake.call_count("close_camera") > 0; }, std::chrono::seconds(5)));
    (void)sdk.is_camera_listed("fake-qhy-0");  // queued behind the close
    CHECK(fake.ref_count("fake-qhy-0") == 0);

    fake.remove_now("");
    driver->set_connected(false);
    CHECK(fake.call_count("close_camera") == 1);
    CHECK(fake.underflow_closes == 0);
}

// #3528: a close that fails at the end of the body is logged, as the loss's own close is: the body still ends, the
// loss and its reason stand, and the Disconnect closes nothing again (the body took the open before it failed).
TEST_CASE("QHY Camera Driver - a close that fails when the exposure body ends keeps the loss (#3528)",
          "[qhy][camera][unit][link][issue3528]") {
    std::atomic<int> close_warns{0};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel level, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn &&
                message.find("close_camera after link loss failed") != std::string_view::npos) {
                ++close_warns;
            }
        });
    auto fake = make_fake();
    fake.exposure_remaining = 1'000'000;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->start_exposure(30.0, true);
    REQUIRE(wait_until([&] { return fake.call_count("get_exposure_remaining") > 0; }));

    fake.fail_from("close_camera");
    fake.set_pulled(true);
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, std::chrono::seconds(5)));
    REQUIRE(wait_until([&] { return close_warns.load() > 0; }, std::chrono::seconds(5)));  // the body's last step
    CHECK(close_warns.load() == 1);
    CHECK(fake.call_count("close_camera") == 1);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().find("no longer listed") != std::string::npos);
    CHECK(not_connected_text([&] { (void)driver->get_image_ready(); }) == driver->get_link_fault());

    fake.clear_fail_from();
    fake.set_pulled(false);
    driver->set_connected(false);  // joins the ended body
    CHECK(fake.call_count("close_camera") == 1);
    CHECK(fake.underflow_closes == 0);
}

// The frame read answers false with no code: the camera's absence from the list is then the evidence.
TEST_CASE("QHY Camera Driver - a failed frame read of a camera gone from the list is a lost link (#3254)",
          "[qhy][camera][unit][link][issue3254]") {
    auto fake = make_fake();
    fake.frame_ok = false;
    fake.before_call = [&](const std::string& fn) {
        if (fn == "get_single_frame") fake.cameras.clear();  // on the body thread, the only one using the fake
    };
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, std::chrono::seconds(5)));
    CHECK(driver->get_link_fault().find("no longer listed") != std::string::npos);
    driver->set_connected(false);  // joins the body
    fake.before_call = nullptr;
}

// Counts the WARNs that announce a lost camera, and restores the sink after.
namespace {
struct CameraLossWarns {
    alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
    std::atomic<int> warns{0};
    CameraLossWarns() {
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Warn && component == "QHY" &&
                    message.find("Camera lost") != std::string_view::npos) {
                    ++warns;
                }
            });
    }
    ~CameraLossWarns() { alpacacore::logging::set_log_sink(previous); }
    CameraLossWarns(const CameraLossWarns&) = delete;
    CameraLossWarns& operator=(const CameraLossWarns&) = delete;
};
}  // namespace

// A removal code on the exposure-remaining poll is the loss, found while the body is inside the SDK. The buffer-size
// call that follows meets the same removal code and finds the link already lost: one WARN, one stamp.
TEST_CASE("QHY Camera Driver - a removal code on the exposure poll is a lost link, announced once (#3254)",
          "[qhy][camera][unit][link][issue3254]") {
    using alpacacore::vendor::qhy::consume_link_lost_at_for_testing;
    auto fake = make_fake();
    fake.remove_from.insert("get_exposure_remaining");
    fake.remove_from.insert("get_mem_length");
    LockedQHYSDK sdk(fake);
    CameraLossWarns warns;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->start_exposure(30.0, true);  // the poll runs while the exposure has time left
    REQUIRE(wait_until([&] { return fake.call_count("get_mem_length") > 0 && !driver->get_connected(); }));
    INFO(driver->get_link_fault());
    CHECK(driver->get_link_fault().find("get_exposure_remaining") != std::string::npos);
    driver->set_connected(false);  // joins the body
    CHECK(warns.warns.load() == 1);
    CHECK(consume_link_lost_at_for_testing(*driver).has_value());
    fake.remove_from.clear();
    CHECK(fake.ref_count("fake-qhy-0") == 0);
}

// A close that fails at the loss is logged: Connected is already false and the caller still gets NotConnected.
TEST_CASE("QHY Camera Driver - a close that fails at the loss still reports NotConnected (#3254)",
          "[qhy][camera][unit][link][issue3254]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    fake.remove_from.insert("set_param");
    fake.throw_from.insert("close_camera");
    (void)not_connected_text([&] { driver->set_gain(5); });
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("close_camera") == 1);
    fake.remove_from.clear();
    fake.throw_from.clear();
    driver->set_connected(false);
}

// A scan that fails is no evidence: the generic error of a failed frame leaves the link up.
TEST_CASE("QHY Camera Driver - a failed camera list is no evidence of a pull (#3254)",
          "[qhy][camera][unit][link][issue3254]") {
    auto fake = make_fake();
    fake.frame_ok = false;
    fake.throw_from.insert("is_camera_listed");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return error_code_of([&] { (void)driver->get_image_ready(); }) != 0; }));
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    fake.throw_from.clear();
    driver->set_connected(false);
}

// The SDK answers a failed temperature read with QHYCCD_ERROR instead of throwing: a camera gone from the list is the
// loss, one that is still listed is not.
TEST_CASE("QHY Camera Driver - a failed temperature read of a camera gone from the list is a lost link (#3254)",
          "[qhy][camera][unit][link][issue3254][taskclock]") {
    for (const bool listed : {true, false}) {
        auto fake = FakeQHYSDK::with_one_cooled_camera();
        fake.params[alpacacore::vendor::qhy::control::CURTEMP] = alpacacore::vendor::qhy::kParamReadError;
        std::atomic<bool> armed{false};
        fake.before_call = [&](const std::string& fn) {
            if (fn != "get_param") return;
            // The temperature-control thread moves CURTEMP toward its target; each read answers the sentinel again.
            fake.params[alpacacore::vendor::qhy::control::CURTEMP] = alpacacore::vendor::qhy::kParamReadError;
            if (armed.load() && !listed) fake.cameras.clear();
        };
        FakeTaskClock clock;
        LockedQHYSDK sdk(fake);
        auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
        TeardownGuard teardown{clock, driver};
        driver->set_connected(true);
        REQUIRE(clock.wait_for_waiters(2, seconds(2)));
        const int polls = fake.call_count("get_param");
        armed = true;
        clock.advance(seconds(1));
        if (listed) {
            REQUIRE(wait_until([&] { return fake.call_count("get_param") > polls; }, std::chrono::seconds(5)));
            CHECK(driver->get_connected());
        } else {
            REQUIRE(wait_until([&] { return !driver->get_connected(); }, std::chrono::seconds(5)));
            CHECK(driver->get_link_fault().find("no longer listed") != std::string::npos);
        }
        CHECK(disconnect_stepping(clock, *driver) < seconds(2));
        fake.before_call = nullptr;  // no worker is left inside the fake
    }
}

// --- Decision 0009: the readout-mode, binning and regulation calls are loss evidence too (issue #3527) --------------

TEST_CASE("QHY Camera Driver - a removal code or a bare pull on a ReadoutMode write is a lost link (#3527)",
          "[qhy][camera][unit][link][issue3527]") {
    for (const bool pulled : {false, true}) {
        INFO((pulled ? "bare pull" : "removal code"));
        auto fake = make_fake();
        LockedQHYSDK sdk(fake);
        auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
        driver->set_connected(true);
        if (pulled) {
            fake.set_pulled(true);
        } else {
            fake.remove_now("set_readout_mode");
        }
        const std::string reason = not_connected_text([&] { driver->set_readout_mode(1); });
        CHECK(reason.find(pulled ? "no longer listed" : "0xfffffffd") != std::string::npos);
        CHECK_FALSE(driver->get_connected());
        CHECK(driver->get_link_fault() == reason);
        CHECK(fake.ref_count("fake-qhy-0") == 0);
        fake.set_pulled(false);
        fake.remove_now("");
        driver->set_connected(false);
    }
}

// The restores after the mode switch (gain, offset, binning, frame size) are device calls too.
TEST_CASE("QHY Camera Driver - a removal code on a restore after a ReadoutMode switch is a lost link (#3527)",
          "[qhy][camera][unit][link][issue3527]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    fake.remove_now("set_bin_mode");
    const std::string reason = not_connected_text([&] { driver->set_readout_mode(1); });
    CHECK(reason.find("0xfffffffd") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault() == reason);
    fake.remove_now("");
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - a removal code or a bare pull on a BinX or BinY write is a lost link (#3527)",
          "[qhy][camera][unit][link][issue3527]") {
    for (const bool pulled : {false, true}) {
        for (const bool axis_y : {false, true}) {
            INFO((pulled ? "bare pull" : "removal code") << (axis_y ? " BinY" : " BinX"));
            auto fake = make_fake();
            LockedQHYSDK sdk(fake);
            auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
            driver->set_connected(true);
            if (pulled) {
                fake.set_pulled(true);  // the bin support query answers false, as the real wrapper does
            } else {
                fake.remove_now("set_bin_mode");
            }
            const std::string reason = not_connected_text([&] {
                if (axis_y) {
                    driver->set_bin_y(2);
                } else {
                    driver->set_bin_x(2);
                }
            });
            CHECK(reason.find(pulled ? "no longer listed" : "0xfffffffd") != std::string::npos);
            CHECK_FALSE(driver->get_connected());
            CHECK(driver->get_link_fault() == reason);
            CHECK(fake.ref_count("fake-qhy-0") == 0);
            fake.set_pulled(false);
            fake.remove_now("");
            driver->set_connected(false);
        }
    }
}

// The binning write used to log the failure and return success with the binning unchanged.
TEST_CASE("QHY Camera Driver - a failed binning write on a listed camera throws and keeps BinX and BinY (#3527)",
          "[qhy][camera][unit][link][issue3527]") {
    for (const char* failing : {"set_bin_mode", "set_resolution"}) {
        INFO(failing);
        auto fake = make_fake();
        LockedQHYSDK sdk(fake);
        auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
        driver->set_connected(true);
        REQUIRE(driver->get_bin_x() == 1);
        fake.fail_from(failing);
        CHECK(error_code_of([&] { driver->set_bin_x(2); }) == AlpacaError::DriverException);
        CHECK(error_code_of([&] { driver->set_bin_y(2); }) == AlpacaError::DriverException);
        CHECK(driver->get_bin_x() == 1);
        CHECK(driver->get_bin_y() == 1);
        CHECK(driver->get_connected());
        CHECK(driver->get_link_fault().empty());
        fake.clear_fail_from();
        driver->set_connected(false);
    }
}

// The ReadoutMode switch, the binning write and the regulation step each fail with the generic error.
TEST_CASE("QHY Camera Driver - a generic failure on a listed camera keeps the link on all three paths (#3527)",
          "[qhy][camera][unit][link][issue3527][taskclock]") {
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    FakeTaskClock clock;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);
    REQUIRE(driver->get_cooler_on());
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));

    fake.fail_from("set_readout_mode");
    CHECK(error_code_of([&] { driver->set_readout_mode(1); }) == AlpacaError::DriverException);
    CHECK(driver->get_connected());
    fake.fail_from("set_bin_mode");
    CHECK(error_code_of([&] { driver->set_bin_x(2); }) == AlpacaError::DriverException);
    CHECK(driver->get_connected());

    fake.fail_from("control_temp");
    const int steps = fake.call_count("control_temp");
    // The second failed step runs after the first one's handling has returned.
    REQUIRE(wait_until(
        [&] {
            clock.advance(seconds(1));
            return fake.call_count("control_temp") >= steps + 2;
        },
        std::chrono::seconds(5)));
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    fake.clear_fail_from();
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

// Only the regulation step fails here. The real wrapper reads only the removal code from ControlQHYCCDTemp, so on
// hardware this step meets a lost link only as that code (or a handle already closed); a bare pull, which answers the
// generic code, is found by the telemetry poll instead (the "idle cooled camera" case above). The second run throws a
// generic error, which the real wrapper never does here: it pins only that the driver then asks the camera list.
TEST_CASE(
    "QHY Camera Driver - a removal code on a regulation step is a lost link and any other throw asks the list "
    "(#3527)",
    "[qhy][camera][unit][link][issue3527][taskclock]") {
    using alpacacore::vendor::qhy::consume_link_lost_at_for_testing;
    for (const bool unlisted : {false, true}) {
        INFO((unlisted ? "generic throw (fake only), camera unlisted" : "removal code"));
        auto fake = FakeQHYSDK::with_one_cooled_camera();
        FakeTaskClock clock;
        LockedQHYSDK sdk(fake);
        auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
        TeardownGuard teardown{clock, driver};
        driver->set_connected(true);
        REQUIRE(driver->get_cooler_on());
        REQUIRE(clock.wait_for_waiters(2, seconds(2)));  // both workers wait out their 1 s step: none is in the fake
        if (unlisted) {
            fake.fail_from("control_temp");
            fake.cameras.clear();
        } else {
            fake.remove_now("control_temp");
        }
        clock.advance(seconds(1));
        REQUIRE(wait_until([&] { return !driver->get_connected(); }, std::chrono::seconds(5)));
        CHECK(driver->get_link_fault().find(unlisted ? "no longer listed" : "0xfffffffd") != std::string::npos);
        CHECK(driver->get_device_state().empty());
        CHECK(consume_link_lost_at_for_testing(*driver).has_value());
        fake.clear_fail_from();
        fake.remove_now("");
        CHECK(disconnect_stepping(clock, *driver) < seconds(2));
    }
}

// --- Decision 0009: a bare pull answers only the generic error, so any failed call asks the list (issue #3591) -------

// On the rig a pulled QHY5III585M answered every call with the generic QHYCCD_ERROR: a Gain or Offset write or a
// StartExposure failed with a DriverException and Connected stayed true.
TEST_CASE("QHY Camera Driver - a bare pull answers a Gain, Offset or StartExposure write with the loss (#3591)",
          "[qhy][camera][unit][link][issue3591]") {
    const std::string member = GENERATE(as<std::string>{}, "Gain", "Offset", "StartExposure");
    INFO(member);
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    const auto write = [&] {
        if (member == "Gain") {
            driver->set_gain(5);
        } else if (member == "Offset") {
            driver->set_offset(5);
        } else {
            driver->start_exposure(0.05, true);
        }
    };
    fake.set_pulled(true);  // every write answers the generic error, and the range query "not available"
    const std::string reason = not_connected_text(write);
    CHECK(reason.find("no longer listed") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault() == reason);
    CHECK(driver->get_device_state().empty());
    CHECK(fake.ref_count("fake-qhy-0") == 0);

    fake.set_pulled(false);
    driver->set_connected(true);  // the next Connect relinks
    CHECK(driver->get_connected());
    CHECK_NOTHROW(driver->set_gain(5));
    driver->set_connected(false);
}

// Issue #3878: the wrapper refuses every call on a camera its unplug callback saw leave, also the reads around a write,
// which used to answer "not available". An uncooled camera has no worker that would find the loss later.
// Falsified by: qhy_camera_driver.cpp set_gain(), set_offset() or set_readout_mode() making the named read outside
// on_link(), or cache_read() or read_range() keeping a lost link as the property's error.
TEST_CASE("QHY Camera Driver - a read around a Gain, Offset or ReadoutMode write finds the loss (#3878)",
          "[qhy][camera][unit][link][issue3878]") {
    const auto [member, refused] = GENERATE(table<std::string, std::string>({
        {"Gain", "get_param_range"},
        {"Gain", "get_param"},
        {"Offset", "get_param_range"},
        {"Offset", "get_param"},
        {"ReadoutMode", "get_param_range"},
        {"ReadoutMode", "get_chip_info"},
        {"ReadoutMode", "get_param"},
    }));
    INFO(member << ", refused in " << refused);
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    fake.remove_now(refused);
    const std::string reason = not_connected_text([&, &member = member] {
        if (member == "Gain") {
            driver->set_gain(5);
        } else if (member == "Offset") {
            driver->set_offset(5);
        } else {
            driver->set_readout_mode(1);
        }
    });
    CHECK_FALSE(reason.empty());
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault() == reason);
    CHECK(fake.ref_count("fake-qhy-0") == 0);
    fake.remove_now("");
    driver->set_connected(true);
    CHECK_NOTHROW(driver->set_gain(5));
    driver->set_connected(false);
}

// Falsified by: qhy_camera_driver.cpp cache_read() or read_range() keeping a lost link as the property's error, so a
// camera unplugged late in the Connect is published as connected.
TEST_CASE("QHY Camera Driver - a camera lost during the Connect's property reads fails the Connect (#3878)",
          "[qhy][camera][unit][link][issue3878]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    const std::string refused = GENERATE(as<std::string>{}, "get_param", "get_param_range");
    INFO("refused in " << refused);
    // The camera leaves at the first Gain read. The exposure range, read earlier in the Connect, still answers.
    fake.before_call = [&](const std::string& fn) {
        if (fn == "get_param") fake.remove_now(refused);
    };
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    fake.before_call = nullptr;
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.ref_count("fake-qhy-0") == 0);
    fake.remove_now("");
    CHECK_NOTHROW(driver->set_connected(true));
    driver->set_connected(false);
}

// Issue #3688 (rig, QHY5III585M, 2026-12-20): a camera pulled and plugged back in while idle is listed again, and
// every call on the old handle answers the generic error, so a listed camera's failure used to keep Connected true
// for ever. The wrapper's sysfs check finds the USB device renumbered.
// Falsified by: qhy_camera_driver.cpp gone_reason() losing its sdk_.camera_replugged() step (the write throws
// DriverException and Connected stays true).
TEST_CASE("QHY Camera Driver - a pull and replug no call saw answers the next failing write with the loss (#3688)",
          "[qhy][camera][unit][link][issue3688]") {
    const std::string member = GENERATE(as<std::string>{}, "Gain", "Offset", "StartExposure");
    INFO(member);
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    const auto write = [&] {
        if (member == "Gain") {
            driver->set_gain(5);
        } else if (member == "Offset") {
            driver->set_offset(5);
        } else {
            driver->start_exposure(0.05, true);
        }
    };
    fake.set_replugged(true);  // listed again; every call on the old handle answers the generic error
    const std::string reason = not_connected_text(write);
    CHECK(reason.find("unplugged and plugged back in") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault() == reason);
    CHECK(driver->get_device_state().empty());
    CHECK(fake.ref_count("fake-qhy-0") == 0);  // the dead handle is closed at the loss

    fake.set_replugged(false);
    driver->set_connected(true);  // only the client's Connect relinks, with a fresh open
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK_NOTHROW(driver->set_gain(5));
    driver->set_connected(false);
}

// A replug check that fails is no evidence: the listed camera's generic failure keeps the link (decision 0009).
// Falsified by: gone_reason() reading a throwing camera_replugged() as a replug.
TEST_CASE("QHY Camera Driver - a failed replug check is no evidence of a pull (#3688)",
          "[qhy][camera][unit][link][issue3688]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    fake.throw_from.insert("set_param");
    fake.throw_from.insert("camera_replugged");
    require_alpaca_error([&] { driver->set_gain(5); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    fake.throw_from.clear();
    driver->set_connected(false);
}

// Issue #3897: an idle camera with no cooler has no temperature poll, so nothing failed after a pull and Connected
// stayed true until the next write or exposure. Its 1 s poll now asks the wrapper's USB record, with no SDK call.
// Falsified by: qhy_camera_driver.cpp set_connected() starting the poll of cooled cameras only.
TEST_CASE("QHY Camera Driver - an idle uncooled camera finds a pull within a second, with no failing call (#3897)",
          "[qhy][camera][unit][link][taskclock][issue3897]") {
    const bool replugged = GENERATE(false, true);
    INFO((replugged ? "pulled and plugged back in" : "pulled"));
    FakeTaskClock clock;
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    const std::string reason = "QHY camera fake-qhy-0 left USB since it was connected";
    std::atomic<int> warnings{0};
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view message) {
        if (message.find("Camera lost: " + reason) != std::string_view::npos) ++warnings;
    });
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, seconds(5)));
    tick(clock, seconds(1), seconds(5));
    CHECK(driver->get_connected());  // still on USB

    if (replugged) {
        fake.set_replugged(true);
    } else {
        fake.set_pulled(true);
    }
    const int listed = fake.call_count("is_camera_listed");
    const int probes = fake.call_count("is_control_available");
    clock.advance(seconds(1));
    REQUIRE(wait_until([&] { return !driver->get_connected(); }));
    REQUIRE(wait_until([&] { return fake.ref_count("fake-qhy-0") == 0; }));  // the dead handle is closed at the loss
    CHECK(driver->get_link_fault() == reason);
    CHECK(not_connected_text([&] { (void)driver->get_gain(); }) == reason);
    CHECK(driver->get_device_state().empty());
    CHECK(fake.call_count("is_camera_listed") == listed);  // no bus scan and no SDK call
    CHECK(fake.call_count("is_control_available") == probes);
    CHECK(warnings == 1);

    fake.set_pulled(false);
    fake.set_replugged(false);
    driver->set_connected(true);  // only the client's Connect relinks
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
}

// Falsified by: qhy_camera_driver.cpp start_usb_watch() letting a refused start escape, which fails the Connect.
TEST_CASE("QHY Camera Driver - an uncooled USB poll that cannot start leaves the camera connected (#3897)",
          "[qhy][camera][unit][link][issue3897]") {
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    alpacacore::vendor::qhy::seams_for_testing(*driver).telemetry_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    std::atomic<int> errors{0};
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Error, [&](auto, std::string_view message) {
        if (message.find("Failed to start the USB check") != std::string_view::npos) ++errors;
    });
    CHECK_NOTHROW(driver->set_connected(true));
    CHECK(driver->get_connected());
    CHECK(errors == 1);
    CHECK_NOTHROW(driver->set_gain(5));
    driver->set_connected(false);
}

// Another QHY device's replug and a check that fails are no evidence against this camera (decision 0009).
// Falsified by: qhy_camera_driver.cpp lose_if_left_usb() asking camera_replugged() instead of camera_left_usb(), or
// reading a throwing check as a pull.
TEST_CASE("QHY Camera Driver - the uncooled USB poll keeps the link without certain evidence (#3897)",
          "[qhy][camera][unit][link][taskclock][issue3897]") {
    const bool check_fails = GENERATE(false, true);
    INFO((check_fails ? "the check fails" : "another QHY device was replugged"));
    FakeTaskClock clock;
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, seconds(5)));
    if (check_fails) {
        fake.fail_from("camera_left_usb");
    } else {
        fake.set_other_camera_replugged(true);
    }
    const int checks = fake.call_count("camera_left_usb");
    tick(clock, seconds(1), seconds(5));
    tick(clock, seconds(1), seconds(5));
    CHECK(fake.call_count("camera_left_usb") == checks + 2);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    fake.clear_fail_from();
}

// The exposure body owns the camera while a frame is out: it finds a pull itself, by the failing frame call.
// Falsified by: qhy_camera_driver.cpp start_telemetry_thread() losing the uncooled poll's session_.busy() skip.
TEST_CASE("QHY Camera Driver - the uncooled USB poll skips its check during an exposure (#3897)",
          "[qhy][camera][unit][link][taskclock][issue3897]") {
    FakeTaskClock clock;
    auto fake = make_fake();
    SdkGate gate;
    gate.arm(fake, "start_single_frame");
    alpacacore::vendor::qhy::QHYSDK& sdk = fake;  // undecorated: the held call must not block the poll's
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver, &gate};
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, seconds(5)));
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    const int checks = fake.call_count("camera_left_usb");
    tick(clock, seconds(1), seconds(5));
    tick(clock, seconds(1), seconds(5));
    CHECK(fake.call_count("camera_left_usb") == checks);
    CHECK(driver->get_connected());
}

// PulseGuide used to log the failed guide call and report success, so a guider never learnt the camera was gone.
TEST_CASE("QHY Camera Driver - a bare pull fails a guide pulse with the loss, until the next Connect (#3591)",
          "[qhy][camera][unit][link][issue3591][taskclock]") {
    FakeTaskClock clock;  // the pulse does not end on time: only its body ends it, with the kept failure
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    std::atomic<int> warns{0};
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view message) {
        if (message.find("PulseGuide worker failed") != std::string_view::npos) ++warns;
    });
    driver->set_connected(true);
    fake.set_pulled(true);
    driver->pulse_guide(0, 10);  // the initiator returns before the guide call runs
    std::string text;
    REQUIRE(wait_until(
        [&] {
            return error_code_of([&] { (void)driver->get_is_pulse_guiding(); }, &text) == AlpacaError::NotConnected;
        },
        std::chrono::seconds(5)));
    CHECK(text.find("no longer listed") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault() == text);
    REQUIRE(wait_until([&] { return warns.load() > 0; }, std::chrono::seconds(5)));  // logged after the loss shows
    CHECK(warns.load() == 1);

    fake.set_pulled(false);
    driver->set_connected(true);
    CHECK_FALSE(driver->get_is_pulse_guiding());  // the Connect cleared the kept failure
    disconnect_stepping(clock, *driver);
}

// A Disconnect does not join the pulse slot, so a guide call of the old session can fail after the next Connect: its
// failure must not be raised on the new session (review finding on #3591).
TEST_CASE("QHY Camera Driver - a guide call that fails after a reconnect keeps its failure off the new session (#3591)",
          "[qhy][camera][unit][issue3591][taskclock]") {
    FakeTaskClock clock;
    auto fake = make_fake();
    SdkGate gate;  // holds the old session's guide call until the camera has reconnected
    gate.arm(fake, "guide");
    // The fake itself, not LockedQHYSDK: the held guide call must not block the Disconnect's close.
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", fake, clock);
    TeardownGuard teardown{clock, driver, &gate};
    driver->set_connected(true);
    fake.fail_from("guide");
    driver->pulse_guide(0, 10);
    REQUIRE(wait_until([&] { return gate.entered.load(); }, std::chrono::seconds(5)));
    disconnect_stepping(clock, *driver);
    driver->set_connected(true);
    const int scans = fake.call_count("is_camera_listed");
    gate.release = true;  // the old guide call now fails, on a camera that is still listed
    REQUIRE(wait_until([&] { return fake.call_count("is_camera_listed") > scans; }, std::chrono::seconds(5)));
    CHECK_FALSE(wait_until([&] { return error_code_of([&] { (void)driver->get_is_pulse_guiding(); }) != 0; },
                           std::chrono::milliseconds(200)));
    CHECK(driver->get_connected());
    fake.clear_fail_from();
    disconnect_stepping(clock, *driver);
}

// The old session's pulse ends while the new session's pulses still guide: it is not counted in the new session, so
// both of the new pulses must end before IsPulseGuiding clears (#3591, #3910).
// Falsified by: qhy_camera_driver.cpp end_pulse() counting a pulse out without its session check
TEST_CASE("QHY Camera Driver - a pulse of the old session that ends after a reconnect leaves the new pulse guiding",
          "[qhy][camera][unit][issue3591][taskclock]") {
    FakeTaskClock clock;
    auto fake = make_fake();
    SdkGate old_pulse;
    SdkGate first_new;
    SdkGate second_new;
    std::atomic<int> guides{0};
    fake.before_call = [&](const std::string& name) {
        if (name != "guide") return;
        const int n = ++guides;
        if (n == 1) old_pulse.hold();
        if (n == 2) first_new.hold();
        if (n == 3) second_new.hold();
    };
    // The fake itself, not LockedQHYSDK: the held guide calls must not block the Disconnect's close or each other.
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", fake, clock);
    TeardownGuard teardown{clock, driver, &old_pulse, nullptr, &first_new};
    struct ReleaseOnExit {
        SdkGate& gate;
        ~ReleaseOnExit() { gate.release = true; }
    } release_second_new{second_new};
    driver->set_connected(true);
    driver->pulse_guide(0, 10);
    REQUIRE(wait_until([&] { return old_pulse.entered.load(); }, std::chrono::seconds(5)));
    disconnect_stepping(clock, *driver);
    driver->set_connected(true);
    driver->pulse_guide(0, 5000);
    REQUIRE(wait_until([&] { return first_new.entered.load(); }, std::chrono::seconds(5)));
    driver->pulse_guide(2, 5000);
    REQUIRE(wait_until([&] { return second_new.entered.load(); }, std::chrono::seconds(5)));
    old_pulse.release = true;  // the old session's guide call returns
    CHECK_FALSE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(300)));
    first_new.release = true;
    CHECK_FALSE(wait_until([&] { return !driver->get_is_pulse_guiding(); }, std::chrono::milliseconds(300)));
    second_new.release = true;
    CHECK(wait_until([&] { return !driver->get_is_pulse_guiding(); }, std::chrono::seconds(5)));
    disconnect_stepping(clock, *driver);
}

namespace {
// The WARN a body's throw leaves once something else has already failed the exposure. Declare before the driver.
struct StaleFailureLog {
    std::mutex mutex;
    std::string seen;
    alpacacore::test::CaseLogSink sink{alpacacore::logging::LogLevel::Warn,
                                       [this](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.find("stale exposure failed") != std::string_view::npos) {
                                               std::lock_guard<std::mutex> lock(mutex);
                                               seen = message;
                                           }
                                       }};
    std::string line() {
        std::lock_guard<std::mutex> lock(mutex);
        return seen;
    }
};

// A camera on the task clock whose frame read fails with no code (a bare pull's answer) while the SDK still lists
// it: the body's first list check finds it listed and waits for the next one.
struct FrameFailureRig {
    FakeTaskClock clock;
    FakeQHYSDK fake = make_fake();
    LockedQHYSDK sdk{fake};
    std::unique_ptr<alpacacore::CameraDriver> driver;
    int scans_before = 0;

    FrameFailureRig() {
        fake.read_directly = true;  // no settle wait
        fake.frame_ok = false;
        driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
        // The uncooled USB check waits on the clock too (#3897).
        REQUIRE(alpacacore::test::connect_and_park(*driver, clock, seconds(5)));
        scans_before = fake.call_count("is_camera_listed");
    }

    // Starts the exposure and returns once the body's first list check found the camera and it waits on the clock.
    bool start_and_reach_recheck() {
        driver->start_exposure(0.05, true);
        return wait_until([&] { return fake.call_count("is_camera_listed") == scans_before + 1; },
                          std::chrono::seconds(5)) &&
               clock.wait_for_waiters(2, std::chrono::seconds(5));
    }
};
}  // namespace

// GetQHYCCDMemLength answers 0 for a failure without throwing; that answer asks the list too, and goes on asking.
TEST_CASE("QHY Camera Driver - a buffer size of 0 on a listed camera finds the pull on a later check (#3591)",
          "[qhy][camera][unit][link][issue3591][taskclock]") {
    FrameFailureRig rig;
    TeardownGuard teardown{rig.clock, rig.driver};
    rig.fake.mem_length_override = 0u;
    REQUIRE(rig.start_and_reach_recheck());
    CHECK(rig.driver->get_connected());

    rig.fake.set_pulled(true);
    rig.clock.advance(milliseconds(250));
    REQUIRE(wait_until([&] { return !rig.driver->get_connected(); }, std::chrono::seconds(5)));
    CHECK(rig.driver->get_link_fault().find("no longer listed") != std::string::npos);
    CHECK(error_code_of([&] { (void)rig.driver->get_image_ready(); }) == AlpacaError::NotConnected);
    CHECK(rig.fake.call_count("is_camera_listed") == rig.scans_before + 2);
    CHECK(rig.fake.call_count("get_single_frame") == 0);
    rig.fake.set_pulled(false);
}

// The rig's pull during an exposure: the frame read failed 35 ms after the kernel dropped the camera, the one list
// check found it still listed, and the exposure failed with "The camera failed to deliver the frame".
TEST_CASE("QHY Camera Driver - a frame read the camera list still holds finds the pull on a later check (#3591)",
          "[qhy][camera][unit][link][issue3591][taskclock]") {
    StaleFailureLog log;
    FrameFailureRig rig;
    TeardownGuard teardown{rig.clock, rig.driver};
    REQUIRE(rig.start_and_reach_recheck());
    CHECK(rig.driver->get_connected());

    rig.fake.set_pulled(true);  // the SDK drops the camera from its list
    rig.clock.advance(milliseconds(250));
    REQUIRE(wait_until([&] { return !rig.driver->get_connected(); }, std::chrono::seconds(5)));
    REQUIRE(wait_until([&] { return !log.line().empty(); }, std::chrono::seconds(5)));
    CHECK(log.line().find("no longer listed") != std::string::npos);
    CHECK(rig.driver->get_link_fault().find("no longer listed") != std::string::npos);
    CHECK(error_code_of([&] { (void)rig.driver->get_image_ready(); }) == AlpacaError::NotConnected);
    CHECK(rig.fake.call_count("is_camera_listed") == rig.scans_before + 2);
    rig.fake.set_pulled(false);
    CHECK(disconnect_stepping(rig.clock, *rig.driver) < seconds(2));
}

TEST_CASE("QHY Camera Driver - a frame read that fails on a listed camera fails after the re-check window (#3591)",
          "[qhy][camera][unit][link][issue3591][taskclock]") {
    // The failing call, and the text the exposure keeps: the SDK's own when it threw and the camera stayed listed.
    const auto [failing, expected] = GENERATE(table<std::string, std::string>({
        {"", "The camera failed to deliver the frame"},
        {"get_single_frame", "fake: injected failure in get_single_frame"},
        {"get_mem_length", "The camera reported no frame buffer for the exposure"},
    }));
    INFO("throwing call: " << failing);
    FrameFailureRig rig;
    TeardownGuard teardown{rig.clock, rig.driver};
    rig.fake.fail_from(failing);
    REQUIRE(rig.start_and_reach_recheck());
    REQUIRE(rig.clock.drain_until(
        [&] { return error_code_of([&] { (void)rig.driver->get_image_ready(); }) == AlpacaError::DriverException; },
        milliseconds(250), seconds(5)));
    std::string text;
    (void)error_code_of([&] { (void)rig.driver->get_image_ready(); }, &text);
    CHECK(text == expected);
    CHECK(rig.driver->get_connected());
    // One window, whatever failed: at once, then every 250 ms for 1 s.
    CHECK(rig.fake.call_count("is_camera_listed") == rig.scans_before + 5);
    CHECK(disconnect_stepping(rig.clock, *rig.driver) < seconds(2));
}

// The loss fails the exposure itself, so the body's own throw reaches only the log: it names the loss too.
TEST_CASE("QHY Camera Driver - a loss the exposure body finds is the reason its failure is logged with",
          "[qhy][camera][unit][link]") {
    const std::string call = GENERATE(as<std::string>{}, "start_single_frame", "get_mem_length", "get_single_frame");
    INFO("pulled inside " << call);
    StaleFailureLog log;
    auto fake = make_fake();
    fake.read_directly = true;
    fake.before_call = [&](const std::string& fn) {
        if (fn == call) fake.set_pulled(true);  // this call then fails with the generic error
    };
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return !log.line().empty(); }, std::chrono::seconds(5)));
    CHECK(log.line().find("no longer listed") != std::string::npos);
    driver->set_connected(false);  // joins the body
    fake.before_call = nullptr;
}

TEST_CASE("QHY Camera Driver - an AbortExposure during the list re-check ends it at once (#3591)",
          "[qhy][camera][unit][link][issue3591][taskclock]") {
    FrameFailureRig rig;
    TeardownGuard teardown{rig.clock, rig.driver};
    REQUIRE(rig.start_and_reach_recheck());
    rig.driver->abort_exposure();
    // No advance: the stop wakes the body's wait, and it asks the list no more. The USB check still waits (#3897).
    REQUIRE(wait_until([&] { return rig.clock.waiter_count() == 1; }, std::chrono::seconds(5)));
    CHECK(rig.driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(rig.driver->get_connected());
    CHECK(rig.fake.call_count("is_camera_listed") == rig.scans_before + 1);
    CHECK(disconnect_stepping(rig.clock, *rig.driver) < seconds(2));
}

// The telemetry poll asked the list once per run of "unsupported" CURTEMP answers: a pull whose one check landed
// while the SDK still listed the camera was never asked about again.
TEST_CASE("QHY Camera Driver - the telemetry poll asks the list on the first three unsupported answers (#3591)",
          "[qhy][camera][unit][link][issue3591][taskclock]") {
    for (const bool pulled_later : {true, false}) {
        INFO((pulled_later ? "the list drops the camera after the first check" : "the camera stays listed"));
        auto fake = FakeQHYSDK::with_one_cooled_camera();
        std::atomic<int> scans{0};
        fake.before_call = [&](const std::string& fn) {
            // On the poll thread, the only one asking the list: the second check finds the camera gone.
            if (fn == "is_camera_listed" && ++scans == 2 && pulled_later) fake.cameras.clear();
        };
        FakeTaskClock clock;
        LockedQHYSDK sdk(fake);
        auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
        TeardownGuard teardown{clock, driver};
        driver->set_connected(true);
        REQUIRE(clock.wait_for_waiters(2, seconds(2)));  // both workers wait out their 1 s step: none is in the fake
        fake.controls_available.erase(alpacacore::vendor::qhy::control::CURTEMP);  // the poll's answer: unsupported
        if (pulled_later) {
            REQUIRE(clock.drain_until([&] { return !driver->get_connected(); }, seconds(1), seconds(5)));
            CHECK(driver->get_link_fault().find("no longer listed") != std::string::npos);
            CHECK(scans.load() == 2);
        } else {
            // Six polls: the first three ask the list, the rest do not (no USB scan every second).
            for (int poll = 0; poll < 6; ++poll) {
                clock.advance(seconds(1));
                REQUIRE(clock.wait_for_woken_settled(std::chrono::milliseconds(2000)));
            }
            CHECK(driver->get_connected());
            CHECK(scans.load() == 3);
        }
        CHECK(disconnect_stepping(clock, *driver) < seconds(2));
        fake.before_call = nullptr;  // no worker is left inside the fake
    }
}

// Falsified by: qhy_camera_driver.cpp:2395 start_telemetry_thread() starting list_checks_left below
// kUnsupportedListChecks (a camera that never had CURTEMP is asked about twice, not three times)
TEST_CASE("QHY Camera Driver - a camera without CURTEMP from the start is looked up three times (#3591)",
          "[qhy][camera][unit][link][issue3591][taskclock]") {
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    fake.controls_available.erase(alpacacore::vendor::qhy::control::CURTEMP);
    fake.params.erase(alpacacore::vendor::qhy::control::CURTEMP);
    FakeTaskClock clock;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));  // the first poll is done
    for (int poll = 0; poll < 5; ++poll) {
        clock.advance(seconds(1));
        REQUIRE(clock.wait_for_woken_settled(std::chrono::milliseconds(2000)));
    }
    CHECK(driver->get_connected());
    CHECK(fake.call_count("is_camera_listed") == 3);
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

#ifdef ALPACACORE_ENABLE_ZWO
TEST_CASE("QHY Camera Driver - the test seams refuse another vendor's driver", "[qhy][camera][unit][test-seams]") {
    auto other = alpacacore::vendor::zwo::create_zwo_camera_by_index(0, 0);
    CHECK_THROWS_AS(alpacacore::vendor::qhy::seams_for_testing(*other), std::bad_cast);
}
#endif

// Issue #3911: the integrated wheel holds the shared handle, so the camera can keep the last session's readout mode
// over a Disconnect and a Connect, while the driver reports mode 0. What the SDK does with the mode at InitQHYCCD is
// not documented; the fake keeps it, the case the driver must handle.
TEST_CASE("QHY Camera Driver - a reconnect with the integrated wheel connected puts the camera in the mode it reports",
          "[qhy][camera][unit][issue3911]") {
    const bool wheel_connected = GENERATE(true, false);
    CAPTURE(wheel_connected);
    auto fake = FakeQHYSDK::with_one_camera();
    LockedQHYSDK sdk(fake);
    auto wheel = alpacacore::vendor::qhy::create_qhy_filterwheel(0, "fake-qhy-0", sdk);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    if (wheel_connected) wheel->set_connected(true);
    driver->set_connected(true);
    REQUIRE(driver->get_readout_modes().size() == 2);
    driver->set_readout_mode(1);
    REQUIRE(fake.readout_mode() == 1);
    driver->set_connected(false);
    REQUIRE(fake.physical_closes == (wheel_connected ? 0 : 1));

    driver->set_connected(true);
    CHECK(driver->get_readout_mode() == 0);
    CHECK(fake.readout_mode() == 0);
    // Written before the reads that follow the mode, so they describe the mode the camera is in.
    CHECK(fake.mode_at_last_chip_info() == 0);
    driver->set_connected(false);
    wheel->set_connected(false);
}

TEST_CASE("QHY Camera Driver - a Connect sends no readout mode to a camera that has one",
          "[qhy][camera][unit][issue3911]") {
    auto fake = FakeQHYSDK::with_one_camera();
    fake.readout_modes = {"Normal"};
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    CHECK(fake.call_count("set_readout_mode") == 0);
    CHECK(driver->get_readout_mode() == 0);
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - a Connect whose readout mode write fails closes the camera",
          "[qhy][camera][unit][issue3911]") {
    auto fake = FakeQHYSDK::with_one_camera();
    fake.fail_from("set_readout_mode");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    require_alpaca_error([&] { driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.physical_opens == fake.physical_closes);
}

// --- Issue #3922 ----------------------------------------------------------------------------------------------------

// The set point is a value the regulation step reads: it is taken at any time and sent once the exposure is over.
// Falsified by: qhy_camera_driver.cpp set_set_ccd_temperature() calling ensure_not_exposing_locked(), or the
// regulation step running while session_.busy().
TEST_CASE("QHY Camera Driver - SetCCDTemperature during an exposure is taken and sent after it (#3922)",
          "[qhy][camera][unit][taskclock][issue3922]") {
    struct CooledSDK : FakeQHYSDK {
        CooledSDK() : FakeQHYSDK(FakeQHYSDK::with_one_cooled_camera()) {}
        std::atomic<double> applied_target{100.0};
        void control_temp(const std::string& id, double target) override {
            FakeQHYSDK::control_temp(id, target);
            applied_target = target;
        }
    } fake;
    FakeTaskClock clock;
    // Without it the fake's exposure is over right after the 1 s settle: the step below then ends the exposure and
    // wakes the regulation together, and a regulation that runs last sends the target.
    fake.set_timing_clock(&clock);
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);
    driver->set_cooler_on(true);
    REQUIRE(wait_until([&] { return fake.call_count("control_temp") >= 1; }));
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    driver->start_exposure(600.0, true);
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    const int sent = fake.call_count("control_temp");

    CHECK(error_code_of([&] { driver->set_set_ccd_temperature(-17.5); }) == 0);
    CHECK(driver->get_set_ccd_temperature() == -17.5);
    clock.advance(seconds(1));
    REQUIRE(clock.wait_for_woken_settled(seconds(2)));
    CHECK(fake.call_count("control_temp") == sent);

    driver->abort_exposure();
    REQUIRE(wait_until([&] {
        clock.advance(seconds(1));
        return fake.applied_target.load() == -17.5;
    }));
}

// Falsified by: async_connectable.h consume_pending_disconnect() clearing pending_disconnect_ on every call.
TEST_CASE("QHY Camera Driver - a Disconnect that overtakes a lost camera's Connect clears the loss (#3922)",
          "[qhy][camera][unit][link][taskclock][issue3922]") {
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    FakeTaskClock clock;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    fake.set_pulled(true);
    clock.advance(seconds(1));
    REQUIRE(wait_until([&] { return !driver->get_connected(); }));
    REQUIRE(wait_until([&] { return fake.call_count("close_camera") > 0; }));  // the poll closed it and ended
    REQUIRE_FALSE(driver->get_link_fault().empty());
    const int opens = fake.call_count("open_camera");

    alpacacore::test::disconnect_overtakes_connect(*driver, [&] { clock.advance(seconds(1)); });
    CHECK(driver->get_link_fault().empty());
    CHECK(fake.call_count("open_camera") == opens);
    CHECK(fake.ref_count("fake-qhy-0") == 0);
}

// ---- Interleavings CI took only by chance (#3371): each case puts one client call at one point of a worker's body
// ----

namespace {

// The exposure body's thread factory: the body waits for `start`, and `ended` is released once it has returned.
auto spawn_exposure_held_by(alpacacore::test::Latch& start, alpacacore::test::Latch& ended) {
    return [&start, &ended](std::function<void()> body) {
        return std::thread([&start, &ended, body = std::move(body)] {
            start.block();
            body();
            ended.release();
        });
    };
}

}  // namespace

// Falsified by: qhy_camera_driver.cpp run_exposure() without its first body_stopped_locked() return (the camera arms an
// exposure that was already aborted).
TEST_CASE("QHY Camera Driver - an exposure aborted before its body runs never arms the camera",
          "[qhy][camera][unit][taskclock][interleaving]") {
    alpacacore::test::Latch start;
    alpacacore::test::Latch ended;
    FakeTaskClock clock;
    auto fake = make_fake();
    fake.before_call = [&](const std::string& name) {
        if (name != "cancel_exposure") return;
        // AbortExposure has marked the exposure stopping, and the session still holds its body: the body runs here.
        start.release();
        ended.block();
    };
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    alpacacore::vendor::qhy::seams_for_testing(*driver).exposure_spawn.set(spawn_exposure_held_by(start, ended));
    TeardownGuard teardown{clock, driver};
    const alpacacore::test::ReleaseLatchOnExit release{start};
    driver->set_connected(true);
    driver->start_exposure(1.0, true);
    REQUIRE(start.wait_entered());
    driver->abort_exposure();
    CHECK(fake.call_count("start_single_frame") == 0);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());
}

// Falsified by: qhy_camera_driver.cpp body_stopped_locked() without disconnecting_ (the camera is armed inside the
// destructor).
TEST_CASE("QHY Camera Driver - an exposure body that starts as the driver is destroyed never arms the camera",
          "[qhy][camera][unit][taskclock][interleaving]") {
    alpacacore::test::Latch start;
    alpacacore::test::Latch ended;
    alpacacore::test::Latch stopping;
    FakeTaskClock clock;
    auto fake = make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    alpacacore::vendor::qhy::seams_for_testing(*driver).exposure_spawn.set(spawn_exposure_held_by(start, ended));
    TeardownGuard teardown{clock, driver};
    const alpacacore::test::ReleaseLatchOnExit release{start};
    driver->set_connected(true);
    driver->start_exposure(1.0, true);
    REQUIRE(start.wait_entered());
    auto* const state_lock = camera_state_lock(*driver);
    std::thread destroyer([&] {
        // Holds the destructor at its first state lock: it refuses new work and has not stopped the exposure yet.
        const QhyMutexWatch watch(state_lock, &stopping);
        driver.reset();
    });
    JoinPumped joiner{clock, destroyer};
    const alpacacore::test::ReleaseLatchOnExit release_destroyer{stopping};
    REQUIRE(stopping.wait_entered());
    start.release();
    REQUIRE(wait_until([&] {
        const std::lock_guard<std::mutex> lock(ended.mutex);
        return ended.open;
    }));
    stopping.release();
    destroyer.join();
    CHECK(fake.call_count("start_single_frame") == 0);
    CHECK(fake.physical_closes == 1);
}

// Falsified by: qhy_camera_driver.cpp still_wanted without its stop_token_ check (the body reads a frame that
// AbortExposure has cancelled, which on a camera blocks).
TEST_CASE("QHY Camera Driver - an AbortExposure that lands right before the frame read stops the read",
          "[qhy][camera][unit][taskclock][interleaving]") {
    alpacacore::test::Latch reading;
    alpacacore::test::Latch body_cancelled;
    std::atomic<int> cancels{0};
    FakeTaskClock clock;
    auto fake = make_fake();
    fake.read_directly = true;
    // Not behind LockedQHYSDK: its cancels wait for each other, and here the body's runs inside the client's.
    fake.before_call = [&](const std::string& name) {
        if (name == "wait for get_single_frame") reading.block();
        if (name != "cancel_exposure") return;
        if (++cancels == 1) {
            // AbortExposure has marked the exposure stopping, and the session still holds its body.
            reading.release();
            body_cancelled.block();
        } else {
            body_cancelled.release();
        }
    };
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", fake, clock);
    TeardownGuard teardown{clock, driver};
    const alpacacore::test::ReleaseLatchOnExit release{reading};
    driver->set_connected(true);
    driver->start_exposure(0.02, true);
    REQUIRE(reading.wait_entered());
    driver->abort_exposure();
    CHECK(fake.call_count("get_single_frame") == 0);
    CHECK(cancels.load() == 2);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());
}

// Falsified by: qhy_camera_driver.cpp stop_all_threads() without session_.busy() (nothing interrupts the read the
// destructor waits for).
TEST_CASE("QHY Camera Driver - destroying a camera whose aborted read still runs cancels that read again",
          "[qhy][camera][unit][taskclock][interleaving]") {
    alpacacore::test::Latch reading;
    std::atomic<int> cancels{0};
    std::atomic<bool> interrupted{false};
    FakeTaskClock clock;
    auto fake = make_fake();
    fake.read_directly = true;
    fake.before_call = [&](const std::string& name) {
        if (name == "get_single_frame") reading.block();
        if (name == "cancel_exposure" && ++cancels == 2) {
            interrupted.store(true);
            reading.release();
        }
    };
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    const alpacacore::test::ReleaseLatchOnExit release{reading};
    driver->set_connected(true);
    driver->start_exposure(0.02, true);
    REQUIRE(reading.wait_entered());
    driver->abort_exposure();
    REQUIRE(cancels.load() == 1);  // this read did not notice it
    driver.reset();
    CHECK(interrupted.load());
    CHECK(fake.physical_closes == 1);
}

// Falsified by: qhy_camera_driver.cpp start_temp_control_thread() without its generation check (the closed
// connection's connect starts a regulation on the new one).
TEST_CASE("QHY Camera Driver - a connect overtaken by a Disconnect and a new Connect starts no temperature worker",
          "[qhy][camera][unit][interleaving]") {
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    LockedQHYSDK sdk(fake);
    WorkerStartGate gate(QHYWorker::Telemetry);
    std::atomic<int> regulations{0};
    auto hold = gate.hook();
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, [&](QHYWorker worker) {
        if (worker == QHYWorker::TempControl) ++regulations;
        hold(worker);
    });
    std::thread first([&] { driver->set_connected(true); });
    JoinOnExit join_first{gate, first};
    REQUIRE(gate.wait_until_held());  // the first connect's next step is its temperature worker
    driver->set_connected(false);
    // The camera comes back with no cooler, so only the first connect can start a temperature worker.
    fake.cameras.front().has_cooler = false;
    std::thread second([&] { driver->set_connected(true); });
    JoinOnExit join_second{gate, second};
    REQUIRE(wait_until([&] { return driver->get_connected(); }));
    gate.release();
    first.join();
    second.join();
    CHECK(driver->get_connected());
    CHECK(regulations.load() == 0);
}

// Falsified by: qhy_camera_driver.cpp start_temp_control_thread()'s body and start_usb_watch()'s body, each without its
// is_open() check (they call a camera another call found lost).
TEST_CASE("QHY Camera Driver - a camera lost between two steps of its worker gets no more calls from it",
          "[qhy][camera][unit][taskclock][link][interleaving]") {
    const bool cooled = GENERATE(true, false);  // the regulation, or the USB check of an uncooled camera
    CAPTURE(cooled);
    const char* const step = cooled ? "control_temp" : "camera_left_usb";
    FakeTaskClock clock;
    auto fake = cooled ? FakeQHYSDK::with_one_cooled_camera() : make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(cooled ? 2 : 1, seconds(2)));  // a cooled camera's telemetry waits too
    fake.remove_now("set_param");
    CHECK(error_code_of([&] { driver->set_gain(10); }) == AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_connected());
    const int calls = fake.call_count(step);
    clock.advance(seconds(1));
    REQUIRE(clock.wait_for_woken_settled(seconds(2)));
    CHECK(fake.call_count(step) == calls);
}

// Falsified by: qhy_camera_driver.cpp start_temp_control_thread()'s body and start_usb_watch()'s body, each without its
// disconnecting_ and generation checks (they call the camera a Disconnect is closing).
TEST_CASE("QHY Camera Driver - a worker step that falls due inside a Disconnect calls nothing",
          "[qhy][camera][unit][taskclock][interleaving]") {
    const bool cooled = GENERATE(true, false);
    CAPTURE(cooled);
    const char* const step = cooled ? "control_temp" : "camera_left_usb";
    alpacacore::test::Latch stopping;
    FakeTaskClock clock;
    auto fake = cooled ? FakeQHYSDK::with_one_cooled_camera() : make_fake();
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    // The Disconnect has refused new work, and has not cancelled the workers yet.
    alpacacore::vendor::qhy::seams_for_testing(*driver).disconnect_stop.set([&] { stopping.block(); });
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(cooled ? 2 : 1, seconds(2)));
    const int calls = fake.call_count(step);
    std::thread disconnector([&] { driver->set_connected(false); });
    JoinPumped joiner{clock, disconnector};
    const alpacacore::test::ReleaseLatchOnExit release{stopping};
    REQUIRE(stopping.wait_entered());
    clock.advance(seconds(1));
    REQUIRE(clock.wait_for_woken_settled(seconds(2)));
    CHECK(fake.call_count(step) == calls);
}
