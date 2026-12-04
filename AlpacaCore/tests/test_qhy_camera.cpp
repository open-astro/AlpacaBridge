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
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <functional>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "camera_percent_cooler_checks.h"
#include "camera_pulse_guide_checks.h"
#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_qhy_sdk.h"
#include "fake_task_clock.h"
#include "locked_qhy_sdk.h"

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

} // namespace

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
    require_alpaca_error([&] { driver->set_set_ccd_temperature(0.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_cooler_on(true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_cooler_on(false); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("QHY Camera Driver - Disconnected state", "[qhy][camera][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_camera_by_index(0, 0);

    for (double duration : {-1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        require_alpaca_error([&] { driver->start_exposure(duration, true); }, AlpacaError::InvalidValue);
    }

    require_alpaca_error([&]() { (void)driver->get_camera_state(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_is_pulse_guiding() == false);
    CHECK(driver->get_can_abort_exposure() == true);
    CHECK(driver->get_can_stop_exposure() == false);
    CHECK(driver->get_can_asymmetric_bin() == false);
    CHECK(driver->get_has_shutter() == false);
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
    REQUIRE(driver->get_is_pulse_guiding() == false);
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
    CHECK(driver->get_sensor_name() == "FakeQHY600");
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

    // No worker threads run for an uncooled camera, so editing the fake
    // directly here does not race the driver.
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
    auto fake = make_fake();  // exactly one camera, index 0
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera_by_index(0, 5, sdk);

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
    // open-astro#941. The telemetry worker's first CURTEMP poll lands after
    // Connected=true returns, so a read in that window failed with
    // InvalidOperation. Connect now seeds the cache with one CURTEMP read.
    // open-astro#1307: connect also starts the temperature-control worker
    // (cooler on, target 0 C), which steps CURTEMP toward 0 and the telemetry
    // worker then overwrites the seed, so a slow build read -4.5 for -5.0.
    // A negligible step (0.0 would settle at once) keeps CURTEMP at the seeded
    // value, as the neighbouring case at the telemetry restart does.
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    fake.temp_settle_step_c = 1e-9;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    CHECK(driver->get_ccd_temperature() == Catch::Approx(-5.0));
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - a failed connect-time CURTEMP read keeps CCDTemperature an error",
          "[qhy][camera][unit]") {
    // open-astro#941. The seed read failing must neither fail the connect nor
    // be replaced by the setpoint or a fixed number.
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    fake.throw_from.insert("get_param");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    require_alpaca_error([&] { (void)driver->get_ccd_temperature(); }, alpacacore::AlpacaError::InvalidOperation);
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
    // stalled must not replace the body a newer connection started.
    using alpacacore::vendor::qhy::control::CURTEMP;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    fake.temp_settle_step_c = 1e-9;
    LockedQHYSDK sdk(fake);
    WorkerStartGate gate(QHYWorker::Telemetry);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, gate.hook());

    std::thread connector([&]() { driver->set_connected(true); });
    JoinOnExit join_connector{gate, connector};
    REQUIRE(gate.wait_until_held());
    driver->set_connected(false);
    std::thread reconnector([&]() { driver->set_connected(true); });
    JoinOnExit join_reconnector{gate, reconnector};
    // Let the reconnect run as far as it can while the stale start is held.
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    gate.release();
    connector.join();
    reconnector.join();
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

// Issue #2292: get_single_frame was the one SDK call in the exposure worker outside a try/catch, so a throw from it
// (the wrapper's NotConnected for a closed handle) left the raw std::thread body and ended the process in
// std::terminate. It now fails the exposure with the SDK's text, like a false return.
TEST_CASE("QHY Camera Driver - a throwing frame read fails the exposure instead of ending the process (#2292)",
          "[qhy][camera][unit][issue2292]") {
    auto fake = make_fake();
    fake.frame_throw = "QHY camera not open: fake-qhy-0";
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    driver->start_exposure(0.1, true);
    REQUIRE(wait_until([&] { return error_code_of([&] { (void)driver->get_image_ready(); }) != 0; }));
    std::string what;
    try {
        (void)driver->get_image_ready();
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        what = ex.what();
    }
    CHECK(what.find("QHY camera not open: fake-qhy-0") != std::string::npos);
    // The next StartExposure clears the stored failure.
    fake.frame_throw.reset();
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
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == alpacacore::AlpacaError::DriverException);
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
    std::atomic<bool> throw_pwm_once{false};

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
            if (throw_pwm_once.exchange(false)) throw 7;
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
milliseconds step_until(FakeTaskClock& clock, const std::function<bool()>& done,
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
    return step_until(clock, [&] { return done.load(); }, milliseconds(10));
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
        step_until(clock, [&] { return done.load(); }, milliseconds(10));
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
    const auto spent = step_until(clock, [&] { return !logs.find(reaped).empty(); });
    gate.release = true;
    step_until(clock, [&] { return done.load(); });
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
    driver->set_connected(true);
    std::thread starter([&] { driver->start_exposure(0.012345, true); });
    JoinPumped joiner{clock, starter, &gate};
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    alpacacore::test::require_last_exposure_unset(*driver);
    clock.advance(milliseconds(500));
    CHECK(driver->get_percent_completed() == 0.0);
    const auto arm_lower = std::chrono::system_clock::now();
    gate.release = true;
    starter.join();
    REQUIRE(clock.wait_for_waiters(1, seconds(2)));  // mandatory post-arm settle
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
    driver->start_exposure(2.0, true);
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
        // Step the clock until the aborter returns: AbortExposure joins the body once the cancel releases its frame
        // call.
        step_until(clock, [&] { return abort_done.load(); });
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
        REQUIRE(wait_until(
            [&] { return error_code_of([&] { (void)driver->get_image_ready(); }) == AlpacaError::DriverException; }));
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
    CHECK(error_code_of([&] { driver->set_readout_mode(1); }) == AlpacaError::DriverException);
    CHECK(fake.call_count("set_readout_mode") == 1);
    CHECK(fake.call_count("init_camera") == 2);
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
    step_until(clock, [&] { return done.load(); });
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
    const bool disconnected_while_blocked = wait_until([&] { return !driver->get_connected(); }, milliseconds(500));
    if (disconnected_while_blocked) {
        CHECK(error_code_of([&] { driver->set_readout_mode(0); }) == AlpacaError::NotConnected);
        CHECK(error_code_of([&] { (void)driver->get_camera_x_size(); }) == AlpacaError::NotConnected);
    }
    CHECK_FALSE(done.load());
    CHECK_FALSE(gate.release.load());
    gate.release = true;
    writer.join();
    disconnector.join();
    CHECK(disconnected_while_blocked);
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
        void guide(const std::string& id, uint32_t direction, uint16_t duration) override {
            struct Finish {
                std::shared_ptr<std::atomic<bool>> done;
                ~Finish() {
                    done->store(true);
                    done->notify_all();
                }
            } finish{guide_finished};
            LockedQHYSDK::guide(id, direction, duration);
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
        std::shared_ptr<std::atomic<bool>> running;
        void register_exposure_worker(const std::string& id, std::shared_ptr<std::atomic<bool>> flag) override {
            running = flag;
            LockedQHYSDK::register_exposure_worker(id, std::move(flag));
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
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver, &gate};
    driver->set_connected(true);
    if (completed_exposure) {
        driver->start_exposure(0.02, true);
        REQUIRE(wait_until([&] { return !sdk.running->load(); }));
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
    step_until(clock, [&] { return abort_done.load(); });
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
    CHECK(error_code_of([&] { driver->start_exposure(1.0, false); }) == AlpacaError::DriverException);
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
    driver->start_exposure(1.0, true);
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
    driver->start_exposure(2.0, true);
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
    step_until(clock, [&] { return abort_done.load(); });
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
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(clock.wait_for_waiters(1, seconds(2)));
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

TEST_CASE("QHY Camera Driver - a pulse guide ends on the injected clock", "[qhy][camera][unit][taskclock]") {
    // Falsified by: qhy_camera_driver.cpp pulse_guide() stamping
    // pulse_guiding_end_ or get_is_pulse_guiding() reading steady_clock::now().
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    // The real guide call blocks for the pulse; hold the fake's the same way, so
    // the worker leaves the flag set and only the end time can clear it.
    gate.arm(fake, "guide");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    REQUIRE(driver->get_can_pulse_guide());

    driver->pulse_guide(0, 500);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));
    CHECK(driver->get_is_pulse_guiding());
    clock.advance(milliseconds(499));
    CHECK(driver->get_is_pulse_guiding());
    clock.advance(milliseconds(1));
    CHECK_FALSE(driver->get_is_pulse_guiding());

    gate.release = true;
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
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
    step_until(clock, [&] { return done.load(); }, milliseconds(2), 150);  // 3 s of task-clock time
    CHECK_FALSE(done.load());
    CHECK(fake.call_count("cancel_exposure") >= 1);
    gate.release = true;
    step_until(clock, [&] { return done.load(); });
    REQUIRE(done.load());
    CHECK_FALSE(sdk.running->load());  // the body returned before the disconnect did
    CHECK(sdk.close_observed.load());
    sdk.LockedQHYSDK::close_camera("fake-qhy-0");
}

// Decision 0020 rule 5 (#1736): AbortExposure stops the SDK exposure first, then ends the exposure and joins its body,
// so it returns only once the body has left the SDK.
TEST_CASE("QHY Camera Driver - AbortExposure stops the SDK exposure before it joins the body",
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
    CHECK_FALSE(sdk.running->load());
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
    alpacacore::vendor::qhy::set_disconnect_stop_hook_for_testing(*driver, [&] { disconnect_parked.block(); });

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
    REQUIRE(disconnect_parked.wait_entered());
    REQUIRE(driver->get_connected());  // the disconnect has not cleared Connected yet

    gate.release = true;
    starter.join();
    CHECK(start_error.load() == AlpacaError::NotConnected);
    CHECK(fake.call_count("start_single_frame") == 0);
    // Still inside the disconnect: no body ran, so no exposure is in flight and no failure was kept.
    CHECK(wait_until([&] { return driver->get_camera_state() == alpacacore::CameraState::Idle; }));
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == 0);

    disconnect_parked.release();
    step_until(clock, [&] { return disconnected.load(); }, milliseconds(10));
    REQUIRE(disconnected.load());
    alpacacore::vendor::qhy::set_disconnect_stop_hook_for_testing(*driver, {});

    driver->set_connected(true);
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == 0);
    CHECK_FALSE(driver->get_image_ready());
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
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

// Decision 0020 rule 5: an AbortExposure that lands while the body is inside ExpQHYCCDSingleFrame finds nothing armed
// yet to cancel. The body checks for the stop right after the arm, cancels what it started and returns before any
// exposure poll or frame read (#2942).
TEST_CASE("QHY Camera Driver - an AbortExposure during the arm call stops the body before its first poll (#2942)",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    SdkGate gate;
    auto fake = make_fake();
    fake.read_directly = true;  // a body that missed the stop would go straight to get_exposure_remaining
    gate.arm(fake, "start_single_frame");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver, &gate};
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return gate.entered.load(); }));  // the body is inside the arm call

    std::atomic<bool> aborted{false};
    std::thread aborter([&] {
        driver->abort_exposure();
        aborted = true;
    });
    JoinPumped joiner{clock, aborter, &gate};
    REQUIRE(wait_until([&] { return fake.call_count("cancel_exposure") == 1; }));  // the stop is marked first
    CHECK_FALSE(aborted.load());  // AbortExposure joins the body, which is still in the arm call
    gate.release = true;
    REQUIRE(wait_until([&] { return aborted.load(); }));
    aborter.join();
    CHECK(fake.call_count("cancel_exposure") == 2);  // the abort's, then the body's own after the arm
    CHECK(fake.call_count("get_exposure_remaining") == 0);
    CHECK(fake.call_count("get_single_frame") == 0);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

TEST_CASE("QHY Camera Driver - destruction stops the SDK exposure and joins a body inside its frame call",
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
    std::atomic<bool> destroyed{false};
    std::thread destroyer([&] {
        driver.reset();
        destroyed = true;
    });
    JoinPumped joiner{clock, destroyer, &gate};
    step_until(clock, [&] { return destroyed.load(); });
    REQUIRE(destroyed.load());
    CHECK(cancels_while_held.load() == 1);
    CHECK_FALSE(sdk.running->load());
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
    step_until(clock, [&] { return done.load(); });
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
    const auto waited = step_until(clock, [&] { return done.load(); });
    REQUIRE(done.load());
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK(waited >= milliseconds(2000));  // CaptureSession::kStartTimeout of task-clock time
    CHECK(fake.call_count("cancel_exposure") >= 1);
    CHECK(fake.call_count("set_param") == writes);  // no setup write queued behind the held call
    gate.release = true;
    REQUIRE(wait_until([&] { return !sdk.running->load(); }));
    driver->start_exposure(0.05, true);
    CHECK(wait_until([&] {
        try {
            return driver->get_image_ready();
        } catch (const alpacacore::AlpacaException&) {
            return false;
        }
    }));
    CHECK(disconnect_stepping(clock, *driver) < seconds(2));
}

// #2721 (decision 0020 rule 5): GetQHYCCDSingleFrame has no timeout and blocks until the exposure ends, and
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
    driver->set_connected(true);
    driver->start_exposure(3600.0, true);
    // The body is parked: inside the frame call, or in its wait on the task clock.
    REQUIRE(wait_until([&] { return gate.entered.load() || clock.waiter_count() > 0; }));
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
    driver->set_connected(true);
    driver->start_exposure(3600.0, true);
    REQUIRE(wait_until([&] { return gate.entered.load() || clock.waiter_count() > 0; }));
    clock.advance(seconds(10));  // mid-exposure

    CHECK(stop_returns_while_frame_held(clock, gate, [&] { driver->set_connected(false); }));
    CHECK_FALSE(gate.entered.load());
    CHECK(fake.call_count("get_single_frame") == 0);
    CHECK(fake.call_count("cancel_exposure") >= 1);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("QHY Camera Driver - an exposure the SDK still reports running is read once its time has passed (#2721)",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    auto fake = make_fake();
    fake.read_directly = true;
    fake.exposure_remaining = 3'600'000;  // the SDK never reports the exposure over
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard guard{clock, driver};
    driver->set_connected(true);
    const auto waits = clock.wait_count();
    driver->start_exposure(2.0, true);
    // The body has armed and waits in its poll: the exposure end is fixed on the task clock, so the advance wakes it.
    REQUIRE(clock.wait_for_wait_count(waits + 1, std::chrono::seconds(5)));
    CHECK(fake.call_count("get_exposure_remaining") > 0);
    CHECK(fake.call_count("get_single_frame") == 0);
    clock.advance(seconds(3));  // past the requested exposure, short of the watchdog

    CHECK(wait_until([&] { return driver->get_image_ready(); }, seconds(2)));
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
    step_until(clock, [&] { return disconnected.load(); });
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
    step_until(clock, [&] { return disconnected.load(); });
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
    step_until(clock, [&] { return exited->load(); });
    REQUIRE(exited->load());
    CHECK(driver->get_cooler_on());
    CHECK(sdk.pwm_off_writes.load() == pwm_before_off);
    disconnect_stepping(clock, *driver);
}

TEST_CASE("QHY Camera Driver - repeated cooler off still writes physical PWM zero once",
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
    REQUIRE(clock.wait_for_waiters(1, seconds(2)));
    const int pwm_before_off = sdk.pwm_off_writes.load();

    driver->set_cooler_on(false);
    // The off worker waits for PID to exit, so a repeated request must neither
    // wait for PID nor lose the hardware write that follows it.
    REQUIRE(clock.wait_for_waiters(2, seconds(2)));
    CHECK_FALSE(driver->get_cooler_on());
    CHECK_NOTHROW(driver->set_cooler_on(false));
    CHECK(sdk.pwm_off_writes.load() == pwm_before_off);
    gate.release = true;
    step_until(clock, [&] { return sdk.pwm_off_writes.load() > pwm_before_off; });
    REQUIRE(sdk.pwm_off_writes.load() == pwm_before_off + 1);
    CHECK_FALSE(driver->get_cooler_on());
    disconnect_stepping(clock, *driver);
    CHECK(sdk.pwm_off_writes.load() == pwm_before_off + 1);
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
    step_until(clock, [&] { return gate.entered.load(); });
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
    step_until(clock, [&] { return release_gate.entered.load(); });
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
    step_until(clock, [&] { return done.load(); });
    REQUIRE(done.load());
    off.join();
    step_until(clock, [&] { return sdk.pwm_off_writes.load() == 1; });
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
            step_until(clock, [&] { return !driver->get_connecting(); });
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
    const auto spent = step_until(clock, [&] { return done.load(); });
    INFO(operation << " elapsed virtual milliseconds: " << spent.count());
    CHECK(done.load());
    CHECK(spent <= milliseconds(2200));
    caller.join();
    gate.release = true;
    telemetry_gate.release = true;
    step_until(clock, [&] { return !sdk.off_running->load(); });
    REQUIRE_FALSE(sdk.off_running->load());
    disconnect_stepping(clock, *driver);
}

TEST_CASE("QHY Camera Driver - PWM zero failures warn once per connection", "[qhy][camera][unit][cooler-logging]") {
    using alpacacore::logging::LogLevel;
    const bool fails = GENERATE(false, true);
    CAPTURE(fails);
    FakeTaskClock clock;
    auto fake = FakeQHYSDK::with_one_cooled_camera();
    if (fails) fake.throw_from.insert("set_param");
    CoolerReviewSDK sdk(fake);
    QhyLogCapture logs;
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    for (int connection = 0; connection < 2; ++connection) {
        driver->set_connected(true);
        for (int attempt = 0; attempt < 2; ++attempt) {
            driver->set_cooler_on(false);
            step_until(clock, [&] { return !sdk.off_running->load(); });
            REQUIRE_FALSE(sdk.off_running->load());
        }
        disconnect_stepping(clock, *driver);
        REQUIRE_FALSE(driver->get_connected());
    }
    const auto levels = logs.levels("MANULPWM,0) failed");
    if (fails) {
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
    sdk.throw_pwm_once = from_action;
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
    step_until(clock, [&] { return !sdk.off_running->load(); });
    REQUIRE_FALSE(sdk.off_running->load());
    if (from_action) {
        CHECK(logs.levels("MANULPWM,0) failed") ==
              std::vector<alpacacore::logging::LogLevel>{alpacacore::logging::LogLevel::Warn});
    } else {
        CHECK_FALSE(logs.find("Cooler OFF cleanup failed").empty());
    }
    CHECK(sdk.pwm_off_writes.load() == 0);
    driver->set_cooler_on(false);
    step_until(clock, [&] { return !sdk.off_running->load(); });
    REQUIRE_FALSE(sdk.off_running->load());
    CHECK(sdk.pwm_off_writes.load() == 1);
    disconnect_stepping(clock, *driver);
    CHECK(fake.physical_opens == fake.physical_closes);
    CHECK(fake.underflow_closes == 0);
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
    CHECK(error_code_of([&] { driver->set_connected(true); }) == AlpacaError::InvalidOperation);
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
    step_until(clock, [&] { return destroyed.load(); }, milliseconds(10));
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
    step_until(clock, [&] { return gate.entered.load(); });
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
    step_until(clock, [&] { return done.load() && client_done.load(); }, milliseconds(10));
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
    const auto spent = step_until(clock, [&] { return done.load() == 2; }, milliseconds(10));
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

TEST_CASE("QHY Camera Driver - a guide call that throws, std or not, still ends IsPulseGuiding",
          "[qhy][camera][unit]") {
    FakeTaskClock clock;  // the pulse does not end on time: only the body clears it
    auto fake = make_fake();
    fake.throw_from.insert("guide");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);

    driver->pulse_guide(0, 10);
    CHECK(wait_until([&] { return !driver->get_is_pulse_guiding(); }));
    REQUIRE(fake.call_count("guide") == 1);

    // No body is inside the fake now; the hook replaces the std failure with a non-std one.
    fake.before_call = [](const std::string& fn) {
        if (fn == "guide") throw 7;
    };
    driver->pulse_guide(1, 10);
    CHECK(wait_until([&] { return !driver->get_is_pulse_guiding(); }));
    CHECK(fake.call_count("guide") == 2);
    disconnect_stepping(clock, *driver);
    fake.before_call = nullptr;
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
    alpacacore::vendor::qhy::set_pulse_spawn_for_testing(*driver, [&spawns](std::function<void()> body) {
        if (spawns.fetch_add(1) > 0) {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        }
        return std::thread(std::move(body));
    });
    driver->set_connected(true);
    // The first pulse's guide call returns at once, so its body lowers the flag while its 500 ms have not run on
    // the clock: nothing older is guiding, yet the restored end time is still ahead.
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
    driver->set_bin_x(2);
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
    FakeTaskClock clock;
    auto fake = FakeQHYSDK::with_one_cooled_camera("");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    require_alpaca_error([&] { driver->set_readout_mode(1); }, AlpacaError::NotConnected);
    clock.advance(seconds(3));
    CHECK(fake.call_count("control_temp") == 0);
    CHECK(fake.call_count("set_readout_mode") == 0);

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

TEST_CASE("QHY Camera Driver - AbortExposure in the pre-download settle cancels the SDK exposure and downloads nothing",
          "[qhy][camera][unit][taskclock]") {
    FakeTaskClock clock;
    auto fake = make_fake();  // read_directly false: the body settles 1 s on the clock first
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk, clock);
    TeardownGuard teardown{clock, driver};
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    REQUIRE(clock.wait_for_waiters(1, seconds(2)));

    driver->abort_exposure();
    CHECK(fake.call_count("cancel_exposure") == 2);  // AbortExposure's, then the stopped settle's
    CHECK(fake.call_count("get_single_frame") == 0);
    CHECK_FALSE(driver->get_image_ready());
}

TEST_CASE("QHY Camera Driver - an exposure-remaining poll that throws falls through to the frame call",
          "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.read_directly = true;
    fake.fail_from("get_exposure_remaining");
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);

    driver->start_exposure(0.001, true);
    CHECK(wait_until([&] { return driver->get_image_ready(); }));
    CHECK(fake.call_count("get_exposure_remaining") >= 1);
    fake.clear_fail_from();
    driver->set_connected(false);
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
    auto fake = make_fake();
    fake.read_directly = true;
    fake.frame_width = 0x80000000U;
    fake.frame_height = 1;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);

    driver->start_exposure(0.001, true);
    std::string message;
    REQUIRE(wait_until([&] { return error_code_of([&] { (void)driver->get_image_ready(); }, &message) != 0; }));
    CHECK(message == "Camera returned invalid image data: frame dimensions overflow the buffer size");
    driver->set_connected(false);
}

TEST_CASE("QHY Camera Driver - with no chip info and no frame size StartExposure is InvalidValue",
          "[qhy][camera][unit]") {
    auto fake = make_fake();
    fake.chip_info_available = false;
    LockedQHYSDK sdk(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_camera(0, "fake-qhy-0", sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_num_x() == 0);

    require_alpaca_error([&] { driver->start_exposure(0.001, true); }, AlpacaError::InvalidValue);
    CHECK(fake.call_count("start_single_frame") == 0);
    driver->set_connected(false);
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

    step_until(clock, [&] { return fake.call_count("control_temp") >= 2; }, milliseconds(10));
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
    alpacacore::vendor::qhy::set_telemetry_spawn_for_testing(*driver, [](std::function<void()>) -> std::thread {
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
    step_until(clock, [&] { return !sdk.off_running->load(); });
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
    alpacacore::vendor::qhy::set_readout_mode_io_wait_hook_for_testing(*driver, [&] {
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
    CHECK(fake.call_count("set_readout_mode") == 0);
    alpacacore::vendor::qhy::set_readout_mode_io_wait_hook_for_testing(*driver, nullptr);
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
