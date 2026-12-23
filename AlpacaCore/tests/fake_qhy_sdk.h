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

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/qhy/detail/qhy_enumeration.h>
#include <alpacacore/vendor/qhy/qhy_sdk_wrapper.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include "fake_timed_completion.h"

namespace alpacacore::test {

/**
 * Scripted fake for the QHYSDK seam (issue #321).
 *
 * QHY is the one vendor whose real SDK cannot run at all on a test runner:
 * the first libqhyccd call spawns PnpEventListenerThread, which segfaults in
 * libusb_hotplug_register_callback when libusb_init failed. Before this fake
 * the QHY drivers had NO automated connect coverage of any kind — neither
 * test_qhy_camera.cpp nor test_qhy_filterwheel.cpp ever reached
 * set_connected(true).
 *
 * Capabilities:
 * - Fault injection: add a method name to `throw_from` and that call throws
 *   AlpacaException(DriverException).
 * - Removal: add a method name to `remove_from` and that call throws the
 *   NotConnected QHYSDKWrapper throws for QHYCCD_ERROR_DEVICELOSE on a CFW call
 *   (issue #1985). The mapping itself is in the wrapper and is not reachable
 *   from here; this is the answer it gives.
 * - `sdk_resource_available = false` makes the three resource-dependent entry
 *   points (enumerate_cameras, get_camera_model, open_camera) throw the
 *   wrapper's "QHY SDK resource not initialized" DriverException — the path
 *   that on real hardware can only be reached by crashing.
 * - Canned devices: fill `cameras`; enumeration returns them verbatim and
 *   opens resolve ids against them.
 * - Ref-counted opens per camera_id, matching the wrapper's open_count: the
 *   camera driver and the CFW driver share ONE handle for one physical
 *   device. `physical_opens`/`physical_closes` count real transitions;
 *   `underflow_closes` counts closes of a camera that was not open (must stay
 *   0 in a correct driver).
 * - Scripted wheel positions: `cfw_position_script` is consumed one read at a
 *   time (last value repeats), so a homing/transit sequence is testable. -1
 *   means "still moving", matching GetQHYCCDCFWStatus.
 *
 * TWO RULES THIS FAKE MUST KEEP (they are not stylistic):
 *
 * 1. NOTHING HERE MAY BLOCK. The camera driver's exposure body (its
 *    util::CaptureSession) and its slot bodies (temperature, telemetry,
 *    cooler-off, pulse guide) are joined with no time bound (issue #1736), so a
 *    blocking fake hangs the driver's disconnect or teardown. The ONE
 *    sanctioned exception is `before_call`, null in every ordinary test: a
 *    case that sets it to block a named method owns the consequences and
 *    must release the block before its driver is destroyed (the three #339
 *    cases). LockedQHYSDK::slowest_call_ms() is the mechanical check that no
 *    method has quietly gained a block; the forward sweep asserts it. The one
 *    timed block is opt-in too: set_timing_clock(), null in every ordinary
 *    test, makes guide() block for its pulse as ControlQHYCCDGuide does
 *    (#2693); the ConformU host sets it, so its disconnect waits at most one
 *    pulse.
 * 2. THE FAKE MUST OUTLIVE EVERY DRIVER BUILT ON IT: the driver and every
 *    body it joins reach the SDK through its `sdk_` reference. Declare the fake before the driver
 *    (locals destroy in reverse order); never stash a driver beyond the
 *    fake's scope. QHYSeamFixture (locked_qhy_sdk.h, #338) owns fake,
 *    decorator and driver in that order so a case cannot get this wrong.
 *
 * default_camera() reports NO cooler. That is deliberate: has_cooler starts
 * the driver's telemetry thread, which is a second thread calling into this
 * fake for the life of the connection (its disconnect is fast since issue
 * #323, when the poll's sleep became an interruptible wait, so the old
 * "blocks up to ~1 s per disconnect" reason is gone). Use
 * default_cooled_camera() when the thermal paths are what's under test, so
 * the cases that don't need them keep to one thread.
 *
 * KNOWN PARITY GAPS — places this fake is deliberately WEAKER than the real
 * wrapper, so a test passing here would not have caught a regression in the
 * corresponding real guard. Each is tracked, and the [stress] follow-up (#321)
 * will exercise them all. One IS relied on: the two binning cases call
 * set_bin_mode() and assert get_mem_length() does not shrink further, so the
 * #365 residual below is load-bearing for them -- making get_mem_length() read
 * wbin_/hbin_ would fail those cases, which is the protection wanted, but it
 * means closing #365 is not free:
 *
 * - set_bin_mode()'s wbin_/hbin_ are WRITE-ONLY: nothing reads them, so a bin
 *   change on its own never moves get_mem_length(). Under the ROI UNITS
 *   convention below that is correct for how the driver drives this fake --
 *   it always pairs a bin change with a set_resolution() carrying the binned
 *   size -- but a test that calls set_bin_mode() alone and expects the length
 *   to shrink, the way the real GetQHYCCDMemLength() does after
 *   SetQHYCCDBinMode, will not see it. Tracked in issue #365.
 * - set_readout_mode() does not re-run init_camera() the way the real one
 *   re-invokes InitQHYCCD, so any init_calls assertion around a mode switch
 *   reads differently here than on hardware. Tracked in issue #335.
 * - get_chip_info() derives has_cooler/is_color/bayer_pattern/has_st4_port/
 *   has_shutter from the canned QHYCameraInfo, where the real one derives all
 *   five from IsQHYCCDControlAvailable. So steering a capability by
 *   adding/removing control::COOLER from `controls_available` has NO effect
 *   here, while the same change on hardware would flip has_cooler. Set the
 *   struct field (or use default_cooled_camera()) instead. Tracked in
 *   issue #337.
 * - get_single_frame() sizes its fake copy from the bpp and channels it
 *   returns (frame_bpp/frame_channels overrides included), still clamped to
 *   the last get_mem_length(); a valid 3-channel 8-bit frame therefore also
 *   needs mem_length_override set to width * height * 3.
 * - exposure_remaining defaults to 0 (the exposure is over), so a case that
 *   does not set it gets the frame call straight after the arm, where a real
 *   camera reports the remaining time during the exposure (#2721). With
 *   set_timing_clock() the fake reports the time left in microseconds until
 *   the EXPOSURE param has passed since start_single_frame (#2693); the SDK
 *   documents no unit, and microseconds never end the wait early.
 * - get_single_frame() never blocks (rule 1), where the real call waits for
 *   the exposure; the driver's own exposure-remaining poll is the wait.
 * - move_cfw() lands the wheel at once unless cfw_reads_per_slot is set, where
 *   the real wheel passes every slot between at about a second each; with it
 *   set the turn is counted in reads, not in time.
 *
 * ROI UNITS — `roi_` is in BINNED pixels, matching the only caller: the driver
 * passes max_width / bin_x to set_resolution() from set_bin_locked(), and
 * ASCOM NumX/NumY (already binned) from start_exposure(). So get_mem_length()
 * shrinks with the binning because the ROI shrinks, NOT by dividing again --
 * doing both would report a quarter of the bytes the SDK owes for the frame it
 * is about to deliver. get_mem_length() and get_single_frame() must agree:
 * hardware cannot deliver an image larger than GetQHYCCDMemLength(), and the
 * "get_single_frame never exceeds get_mem_length" case pins the pair at bin > 1.
 *
 * FIXED since this list was written, kept named so a reader chasing an old
 * comment lands somewhere: get_param() now answers the QHYCCD_ERROR sentinel,
 * not 0.0, for a control missing from `params` (issue #373); and control_temp() now
 * approaches its target by `temp_settle_step_c` per call rather than settling
 * instantly, the way ControlQHYCCDTemp's PID does (issue #390).
 *
 * Not thread-hardened, by design — wrap it in LockedQHYSDK for the [stress]
 * suite so ThreadSanitizer reports point at driver code, not at this file.
 */
class FakeQHYSDK : public vendor::qhy::QHYSDK {
public:
    using QHYCameraInfo = vendor::qhy::QHYCameraInfo;
    using QHYControlRange = vendor::qhy::QHYControlRange;

    // --- scripting knobs ---------------------------------------------------
    std::set<std::string> throw_from;
    // Issue #1985: these calls throw the wrapper's removal answer (NotConnected).
    // Set before any driver thread runs, like throw_from.
    std::set<std::string> remove_from;

    /// Makes every later call of `fn` throw, until clear_fail_from(). Unlike throw_from it is locked, so a case
    /// may set and clear it while the driver runs (contract sweep tier 3).
    void fail_from(const std::string& fn) {
        std::lock_guard<std::mutex> lock(sync_.calls_mutex);
        sync_.failing_fn = fn;
    }
    void clear_fail_from() {
        std::lock_guard<std::mutex> lock(sync_.calls_mutex);
        sync_.failing_fn.clear();
    }

    /// Like remove_from, but locked, so a case may set and clear it while the driver's workers run (issue #3254).
    void remove_now(const std::string& fn) {
        std::lock_guard<std::mutex> lock(sync_.calls_mutex);
        sync_.removing_fn = fn;
    }

    /// A bare USB pull (issue #3254): every later call except enumerate_cameras(), is_camera_listed() and
    /// close_camera() throws the generic DriverException, as the SDK's QHYCCD_ERROR does on the rig (#1985), and the
    /// camera list holds nothing. is_control_available() answers false and control_temp() returns, as the real
    /// wrapper does for a generic code: the one reads only QHYCCD_SUCCESS, the other only the removal code (#3527).
    /// get_param_range() answers "not available", as the real wrapper does for a failed range query (#3591).
    /// Locked, so a case may pull and restore the camera while the driver's workers run.
    void set_pulled(bool pulled) {
        std::lock_guard<std::mutex> lock(sync_.calls_mutex);
        sync_.pulled = pulled;
    }

    /// A pull and a replug with no call in between (issue #3688, rig 2026-12-20): the camera is listed again, but
    /// every later call on the old handle fails as set_pulled() makes it (the rig's StartExposure answered
    /// "SetQHYCCDParam failed (code=0xffffffff)"), and camera_replugged() answers true, as the wrapper's sysfs check
    /// does for the renumbered device.
    void set_replugged(bool replugged) {
        std::lock_guard<std::mutex> lock(sync_.calls_mutex);
        sync_.replugged = replugged;
    }

    /// The open found no QHY USB device in sysfs (#3878): camera_replugged() never answers true, and the wheel calls
    /// reach the SDK on a pulled camera, as before the presence check.
    void set_no_usb_snapshot(bool none) {
        std::lock_guard<std::mutex> lock(sync_.calls_mutex);
        sync_.no_usb_snapshot = none;
    }

    /// Another QHY camera was on USB at the open and has been replugged since (#3526): camera_replugged() answers true,
    /// this camera works on, and camera_left_usb() answers false even for a pull of this camera, whose device cannot be
    /// told from the other one.
    void set_other_camera_replugged(bool replugged) {
        std::lock_guard<std::mutex> lock(sync_.calls_mutex);
        sync_.other_replugged = replugged;
    }

    /// Wheel calls the wrapper refused because the camera left USB, before any SDK call (#3878).
    int cfw_calls_refused() {
        std::lock_guard<std::mutex> lock(sync_.calls_mutex);
        return sync_.cfw_refused;
    }

    /// Test-only hook, run at the top of every forward (open-astro#339).
    /// Null in every ordinary case. See hit(). Read by hit() with NO
    /// synchronisation, like every other knob here: assign and clear it only
    /// while no other thread is inside the fake (the three #339 cases do so
    /// single-threaded, and clear it after joining), never mid-[stress].
    std::function<void(const std::string&)> before_call;
    bool sdk_resource_available = true;
    // false makes get_chip_info() return false (the wrapper's "chip info unreadable" result), so a
    // connect finishes with camera_info_valid_ == false.
    bool chip_info_available = true;
    // Set to "" to reach the empty-cache branch the driver special-cases in
    // get_driver_info()/get_device_sdk_version(): the real wrapper returns an
    // empty string until the SDK resource comes up, so a fake that always
    // answers non-empty can never exercise it.
    std::string sdk_version = "fake-qhy-1.0";
    std::vector<QHYCameraInfo> cameras;
    // Controls the drivers probe. CFWPORT present by default so the filter
    // wheel connects; add/remove to steer capability branches.
    //
    // ST4PORT earns its place differently: no driver path probes it (the camera
    // reads camera_info_.has_st4_port directly), but default_camera() sets that
    // flag true, and leaving the fake's two capability sources disagreeing in
    // the DEFAULT seeding pre-bakes the trap the get_chip_info() parity gap
    // above warns about. Keep the two in step when adding a capability.
    std::set<int> controls_available{
        vendor::qhy::control::BITS16,
        vendor::qhy::control::BIN1X1,
        vendor::qhy::control::BIN2X2,
        vendor::qhy::control::GAIN,
        vendor::qhy::control::OFFSET,
        vendor::qhy::control::EXPOSURE,
        vendor::qhy::control::CFWPORT,
        vendor::qhy::control::CFWSLOTSNUM,
        vendor::qhy::control::ST4PORT,
        // CURTEMP/CURPWM are seeded in `params` below, and since get_param()
        // now answers the QHYCCD_ERROR sentinel for anything missing from
        // `params` (issue #373), membership there reads as "supported". Listing
        // them here too keeps the fake's two capability sources in step, as the
        // note above requires: the driver gates its telemetry read on
        // is_control_available(CURTEMP) (qhy_camera_driver.cpp), so without this
        // the seeded readings were unreachable and the telemetry path silently
        // untested.
        vendor::qhy::control::CURTEMP,
        vendor::qhy::control::CURPWM,
    };
    std::map<int, double> params{
        {vendor::qhy::control::GAIN, 10.0},         {vendor::qhy::control::OFFSET, 20.0},
        {vendor::qhy::control::EXPOSURE, 100000.0}, {vendor::qhy::control::CURTEMP, -5.0},
        {vendor::qhy::control::CURPWM, 30.0},       {vendor::qhy::control::CFWSLOTSNUM, 5.0},
    };
    std::map<int, QHYControlRange> param_ranges{
        {vendor::qhy::control::GAIN, {0.0, 100.0, 1.0, true}},
        {vendor::qhy::control::OFFSET, {0.0, 255.0, 1.0, true}},
        {vendor::qhy::control::EXPOSURE, {100.0, 3600000000.0, 100.0, true}},
    };
    std::vector<std::string> readout_modes{"Full Resolution", "Linearity HDR"};
    // Consumed by get_cfw_position; -1 = in motion. Last entry repeats.
    std::deque<int> cfw_position_script;
    /// 0, the default: move_cfw lands on its slot at once. Above 0, move_cfw scripts the turn instead: the slot it
    /// leaves and each slot it passes read that many times, the wrap from the last slot to 0 reads -1 once, then the
    /// target (the ConformU host sets it, #2697). Read-counted, not timed, so nothing blocks (rule 1).
    int cfw_reads_per_slot = 0;
    bool read_directly = false;  // start_single_frame's return
    bool frame_ok = true;        // get_single_frame's return
    uint32_t exposure_remaining = 0;  // get_exposure_remaining's return; 100 or less: the exposure is over (#2721)
    /// Times the exposure and the guide pulse on `clock` (nullptr, the default: both at once). Set before a driver
    /// uses the fake: start_single_frame() arms the EXPOSURE param, get_exposure_remaining() reports the time left
    /// and guide() blocks for its pulse (#2693).
    void set_timing_clock(util::TaskClock* clock) { timing_.set_clock(clock); }
    // When set, get_single_frame throws this NotConnected text instead of returning, as the real wrapper does for a
    // handle closed under the call (#2292).
    std::optional<std::string> frame_throw;
    std::vector<uint8_t> frame_bytes;
    std::optional<uint32_t> mem_length_override;
    std::optional<uint32_t> frame_width;
    std::optional<uint32_t> frame_height;
    std::optional<uint32_t> frame_bpp;
    std::optional<uint32_t> frame_channels;

    // --- observability -----------------------------------------------------
    //
    // Only `calls` is mutex-guarded (read it via call_count()). Every plain
    // counter below is written by whichever thread made the call and read
    // straight from the test body, which is a data race the moment a driver
    // worker is running concurrently with that read.
    //
    // Sound for every case in these files today, though the reason is not
    // simply "no cooled cameras" -- test_qhy_fake_sdk.cpp has one, the
    // control_temp convergence case, which reads last_temp_target straight
    // from the test body, and since open-astro#323 test_qhy_camera.cpp has
    // cooled cases (the two disconnect-timing cases) that connect a cooled
    // camera, which spawns BOTH the telemetry and the temperature worker.
    // What keeps every read safe is that NO OTHER THREAD is touching the
    // fake at the moment the test body reads: the fake-only file's two cases
    // that do spawn std::threads (the LockedQHYSDK slowest-forward and
    // cancel-overtake cases) join them before anything is read, and its
    // QHYSeamFixture case builds a CameraDriver but connects an uncooled
    // camera and never starts an exposure, so no worker exists before
    // physical_opens is read; the wheel file and the uncooled camera cases
    // build drivers but never start a background worker (their two
    // start_exposure() calls only assert a throw); and the RULE for a cooled
    // case, which every one of them follows, is that its body reads no fake
    // field at all and its workers are joined by the disconnect it measures
    // before the driver is destroyed. A new cooled case that wants to read a
    // counter afterwards must disconnect first, or route the read through
    // the lock.
    //
    // THE FIRST case that reads one of these fields while a driver worker is
    // still running breaks that -- a connected cooled camera whose body then
    // reads a counter, a real exposure in flight, a pulse guide -- and the
    // read becomes a TSan finding in test code, exactly the noise LockedQHYSDK
    // exists to keep out of the [stress] suite. Route them through the same
    // lock before adding such a case. Tracked in issue #331.
    //
    // The same issue covers the mirror-image race on the input side: hit()
    // bumps `calls` under calls_mutex but then reads `throw_from` outside it,
    // so a test body that arms or clears fault injection mid-storm races the
    // call path reading it. Sound today for the same reason (nothing else is
    // calling into the fake while the body writes it) and unsound from the
    // same first case, so fix both together rather than one at a time.
    std::map<std::string, int> calls;
    int physical_opens = 0;
    int physical_closes = 0;
    int underflow_closes = 0;
    int init_calls = 0;
    std::string last_opened_id;
    std::string last_guide_id;
    uint32_t last_guide_direction = 0;
    uint16_t last_guide_duration_ms = 0;
    uint32_t last_single_frame_timeout_ms = 0;
    double last_temp_target = 0.0;
    /// How far control_temp() moves CURTEMP toward its target per call. The
    /// real ControlQHYCCDTemp is a PID that converges over many calls
    /// (issue #390); 0.0 restores the old instant settle.
    double temp_settle_step_c = 0.5;
    int last_cfw_target = -1;

    int ref_count(const std::string& id) const {
        auto it = ref_counts_.find(id);
        return it == ref_counts_.end() ? 0 : it->second;
    }

    /// Thread-safe view of `calls` — driver workers hit the fake concurrently
    /// with the test body.
    int call_count(const char* fn) const {
        std::lock_guard<std::mutex> lock(sync_.calls_mutex);
        auto it = calls.find(fn);
        return it == calls.end() ? 0 : it->second;
    }

    /// How many DISTINCT method names have been called at least once.
    ///
    /// Exists so a test never has to touch `calls` directly: reading
    /// `calls.size()` from a test body is the one read that bypasses the
    /// accessor, and it would have to be found again when issue #331 routes
    /// the rest of the observability state through this lock.
    std::size_t distinct_calls() const {
        std::lock_guard<std::mutex> lock(sync_.calls_mutex);
        return calls.size();
    }

    /// A plausible uncooled mono camera, sized small so get_mem_length() and
    /// the driver's frame buffer stay cheap under a storm.
    static QHYCameraInfo default_camera(const std::string& id, const std::string& model) {
        QHYCameraInfo info;
        info.camera_id = id;
        info.model = model;
        info.max_width = 64;
        info.max_height = 48;
        info.pixel_size_x_um = 3.76;
        info.pixel_size_y_um = 3.76;
        info.bpp = 16;
        info.is_color = false;
        info.bayer_pattern = 0;
        info.has_cooler = false;
        info.has_st4_port = true;
        info.has_shutter = false;
        return info;
    }

    /// Same, but with the TEC — starts the driver's telemetry and temp-control
    /// threads. See the class comment before using this in a connect loop.
    static QHYCameraInfo default_cooled_camera(const std::string& id, const std::string& model) {
        QHYCameraInfo info = default_camera(id, model);
        info.has_cooler = true;
        return info;
    }

    /// A fake holding exactly one default_camera() — the setup every QHY seam
    /// test file needs first (issue #342). It lived as a verbatim `make_fake()`
    /// in three of them, so a change to what a default test fake looks like (a
    /// new entry in `controls_available`, a different canned camera) had to be
    /// made in three places with nothing failing if it was made in two.
    static FakeQHYSDK with_one_camera(const std::string& id = "fake-qhy-0", const std::string& model = "FakeQHY600") {
        FakeQHYSDK fake;
        fake.cameras.push_back(default_camera(id, model));
        return fake;
    }

    /// with_one_camera(), but the camera has a TEC. Read default_cooled_camera()'s
    /// warning before using this in a connect loop.
    static FakeQHYSDK with_one_cooled_camera(const std::string& id = "fake-qhy-0",
                                             const std::string& model = "FakeQHY600") {
        FakeQHYSDK fake;
        fake.cameras.push_back(default_cooled_camera(id, model));
        return fake;
    }

    // --- QHYSDK implementation ---------------------------------------------
    std::vector<QHYCameraInfo> enumerate_cameras() override {
        hit("enumerate_cameras");
        require_resource();
        {
            std::lock_guard<std::mutex> lock(sync_.calls_mutex);
            if (sync_.pulled) return {};
        }
        return cameras;
    }

    // Issue #3254. The real wrapper throws when the scan itself failed (set throw_from "is_camera_listed"), and a
    // pulled camera is not listed.
    bool is_camera_listed(const std::string& camera_id) override {
        hit("is_camera_listed");
        require_resource();
        {
            std::lock_guard<std::mutex> lock(sync_.calls_mutex);
            if (sync_.pulled) return false;
        }
        return known_id(camera_id);
    }

    // A pull takes the device's sysfs directory away, and a replug renumbers it: the wrapper's check reads both as
    // a change (#3688, #3878), unless the open found no QHY device in sysfs (set_no_usb_snapshot).
    bool camera_replugged(const std::string&) override {
        hit("camera_replugged");
        std::lock_guard<std::mutex> lock(sync_.calls_mutex);
        return (sync_.pulled || sync_.replugged || sync_.other_replugged) && !sync_.no_usb_snapshot;
    }

    // Every QHY device of the open's snapshot has left (#3526): a second one still there, or back, leaves this unknown.
    bool camera_left_usb(const std::string&) override {
        hit("camera_left_usb");
        std::lock_guard<std::mutex> lock(sync_.calls_mutex);
        return left_usb_locked();
    }

    bool get_camera_model(const std::string& camera_id, std::string& model) override {
        hit("get_camera_model");
        require_resource();
        for (const auto& cam : cameras) {
            if (cam.camera_id == camera_id) {
                model = cam.model;
                return true;
            }
        }
        return false;
    }

    void open_camera(const std::string& camera_id) override {
        hit("open_camera");
        require_resource();
        const auto cooler = cooler_off_workers_.find(camera_id);
        if (cooler != cooler_off_workers_.end() && cooler->second->load()) {
            throw AlpacaException("Camera cooler OFF is still finishing", AlpacaError::InvalidOperation);
        }
        if (!known_id(camera_id)) {
            // Matches QHYSDKWrapper::open_camera(): OpenQHYCCD returning null
            // for an id it doesn't recognize throws DriverException, not
            // NotConnected -- the real SDK has no concept of "not connected"
            // at this call, only "the open failed".
            throw AlpacaException("fake: unknown QHY camera id '" + camera_id + "'", AlpacaError::DriverException);
        }
        // open-astro#324: model QHYSDKWrapper::open_camera()'s refusal while a
        // registered exposure flag is still true (qhy_sdk_wrapper.cpp, the PR
        // #201 finding): opening a second handle to a physical device with an
        // exposure call still in flight on the old one is undefined territory
        // for the vendor SDK, from either the camera driver or the paired CFW
        // driver reconnecting. Since #1736 the camera driver joins its exposure
        // body before it closes, so only a misbehaving caller reaches it.
        //
        // exposure_workers_ was written and never read, so the fake could not
        // fail a reconnect storm here -- and a reconnect storm is the single
        // most likely [stress] scenario for this driver, i.e. the guard most
        // likely to regress with every test still green.
        //
        // Same order as production: a live handle is reused FIRST, and the
        // zombie flag is consulted only when there is none. The camera + CFW
        // pairing (.github/instructions/qhy.instructions.md, shared handle) has the wheel connect while the
        // camera is mid-exposure; that is a shared open, not a reopen over a
        // zombie, and refusing it here would fail a [stress] run with a false
        // red on the filter-wheel driver (review finding on PR #463).
        auto existing = ref_counts_.find(camera_id);
        if (existing != ref_counts_.end() && existing->second > 0) {
            last_opened_id = camera_id;
            ++existing->second;
            return;
        }
        auto flag_it = exposure_workers_.find(camera_id);
        if (flag_it != exposure_workers_.end() && flag_it->second && flag_it->second->load()) {
            // A refused open records nothing: no last_opened_id, no
            // ref_counts_ entry, exactly as the open did not happen.
            throw AlpacaException(
                "Camera cannot reopen while a previous exposure download is still finishing; try again shortly",
                AlpacaError::InvalidOperation);
        }
        last_opened_id = camera_id;
        ++physical_opens;
        ref_counts_[camera_id] = 1;
    }

    void init_camera(const std::string& camera_id) override {
        hit("init_camera");
        require_open(camera_id);
        ++init_calls;
    }

    void close_camera(const std::string& camera_id) override {
        hit("close_camera");
        auto it = ref_counts_.find(camera_id);
        if (it == ref_counts_.end() || it->second <= 0) {
            ++underflow_closes;
            return;
        }
        if (--it->second == 0) {
            ++physical_closes;
            ref_counts_.erase(it);
        }
    }

    void register_exposure_worker(const std::string& camera_id,
                                  std::shared_ptr<std::atomic<bool>> running_flag) override {
        hit("register_exposure_worker");
        exposure_workers_[camera_id] = std::move(running_flag);
    }

    bool get_chip_info(const std::string& camera_id, QHYCameraInfo& info) override {
        hit("get_chip_info");
        mode_at_last_chip_info_ = readout_mode_;
        require_open(camera_id);
        if (!chip_info_available) return false;
        // QHYSDKWrapper::get_chip_info() never writes info.model at all -- the
        // driver gets the model exclusively from the separate
        // get_camera_model() call, made earlier in the connect sequence.
        // Back-filling it here (an earlier version of this fake did) would
        // hide a regression that dropped that call: the test would still see
        // a correct name under the fake and an empty one on real hardware.
        const std::string model = info.model;
        for (const auto& cam : cameras) {
            if (cam.camera_id == camera_id) {
                info = cam;
                info.model = model;
                return true;
            }
        }
        return false;
    }

    bool is_control_available(const std::string& camera_id, int control_id) override {
        hit("is_control_available");
        require_open(camera_id);
        if (pulled_now()) return false;
        return controls_available.count(control_id) != 0;
    }

    /// What GetQHYCCDParam() returns for a control the camera does not
    /// support: QHYCCD_ERROR, 0xFFFFFFFF, which is about 4.29e9 once the
    /// SDK's `double` return widens it. Named here so a test can say what it
    /// expects without spelling the constant out (issue #373).
    static constexpr double kUnsupportedControl = 4294967295.0;

    double get_param(const std::string& camera_id, int control_id) override {
        hit("get_param");
        require_open(camera_id);
        auto it = params.find(control_id);
        // Not 0.0: the real wrapper returns GetQHYCCDParam() raw, and the SDK
        // answers the QHYCCD_ERROR sentinel for an unsupported control. A fake
        // answering a plausible zero is the more dangerous of the two, because
        // modelling "unsupported" by dropping an entry from `params` would hand
        // the driver a value it has no reason to reject where hardware hands it
        // one it must (issue #373).
        return it == params.end() ? kUnsupportedControl : it->second;
    }

    QHYControlRange get_param_range(const std::string& camera_id, int control_id) override {
        hit("get_param_range");
        require_open(camera_id);
        auto it = param_ranges.find(control_id);
        if (it == param_ranges.end() || pulled_now()) {
            return QHYControlRange{0.0, 0.0, 0.0, false};
        }
        return it->second;
    }

    void set_param(const std::string& camera_id, int control_id, double value) override {
        hit("set_param");
        require_open(camera_id);
        params[control_id] = value;
    }

    vendor::qhy::CoolerOffAction prepare_cooler_off(const std::string& camera_id,
                                                    std::shared_ptr<std::atomic<bool>> running_flag) override {
        hit("prepare_cooler_off");
        require_open(camera_id);
        cooler_off_workers_[camera_id] = std::move(running_flag);
        ++ref_counts_[camera_id];
        auto lease = std::shared_ptr<void>(this, [this, camera_id](void*) { close_camera(camera_id); });
        return
            [this, camera_id, lease = std::move(lease)] { set_param(camera_id, vendor::qhy::control::MANULPWM, 0.0); };
    }

    void set_resolution(const std::string& camera_id, uint32_t start_x, uint32_t start_y, uint32_t width,
                        uint32_t height) override {
        hit("set_resolution");
        require_open(camera_id);
        roi_ = {start_x, start_y, width, height};
    }

    void set_bin_mode(const std::string& camera_id, uint32_t wbin, uint32_t hbin) override {
        hit("set_bin_mode");
        require_open(camera_id);
        wbin_ = wbin;
        hbin_ = hbin;
    }

    void set_bits_mode(const std::string& camera_id, uint32_t bits) override {
        hit("set_bits_mode");
        require_open(camera_id);
        bits_ = bits;
    }

    uint32_t get_mem_length(const std::string& camera_id) override {
        hit("get_mem_length");
        require_open(camera_id);
        const uint32_t bytes_per_px = (bits_ > 8) ? 2U : 1U;
        // ROI CONVENTION (issue #365, settled in review -- this body is
        // UNCHANGED by that investigation, which is the point): roi_ is in
        // BINNED pixels, because that is what the only caller passes --
        // set_bin_locked() calls set_resolution(0, 0, max_width / bin_x,
        // max_height / bin_y), and start_exposure() passes num_x_/num_y_, which
        // are ASCOM NumX/NumY and therefore binned too. So the length DOES
        // shrink with the binning, via a smaller ROI, and dividing by
        // wbin_/hbin_ here as well would report a quarter of the bytes the SDK
        // must return for the frame it is about to deliver -- a new parity lie
        // in place of the old one, and a heap overflow in any test that sizes
        // its buffer from this and then calls get_single_frame() (proven with
        // ASan: 384-byte buffer, 1536-byte memset). set_bin_mode()'s
        // wbin_/hbin_ therefore stay write-only -- see the parity gap above.
        //
        // This value and what get_single_frame() reports must stay in step:
        // hardware cannot deliver an image larger than GetQHYCCDMemLength().
        // The contract case "get_single_frame never exceeds get_mem_length"
        // pins that pairing at bin > 1.
        const uint32_t length = mem_length_override.value_or(roi_.width * roi_.height * bytes_per_px);
        // open-astro#328: remember what this call promised. get_single_frame()
        // clamps its write to it, so a set_resolution()/set_bits_mode() landing
        // between the driver's get_mem_length() -> allocate -> get_single_frame()
        // sequence cannot make the fake write more bytes than the caller's
        // buffer actually holds. LockedQHYSDK serialises individual calls, not
        // that three-step sequence, and the [stress] storms race exactly it.
        last_mem_length_ = length;
        return length;
    }

    bool start_single_frame(const std::string& camera_id) override {
        hit("start_single_frame");
        require_open(camera_id);
        const auto exposure_us = params.find(vendor::qhy::control::EXPOSURE);  // find(), not operator[] (#510)
        timing_.start(std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double, std::micro>(exposure_us == params.end() ? 0.0 : exposure_us->second)));
        return read_directly;
    }

    uint32_t get_exposure_remaining(const std::string& camera_id) override {
        hit("get_exposure_remaining");
        require_open(camera_id);
        if (!timing_.ready()) {
            const auto left = std::chrono::ceil<std::chrono::microseconds>(timing_.remaining()).count();
            return static_cast<uint32_t>(std::min<std::int64_t>(left, std::numeric_limits<uint32_t>::max()));
        }
        return exposure_remaining;
    }

    bool get_single_frame(const std::string& camera_id, uint8_t* buffer, uint32_t& width, uint32_t& height,
                          uint32_t& bpp, uint32_t& channels,
                          const vendor::qhy::StillWanted& still_wanted = nullptr) override {
        if (!wanted("wait for get_single_frame", still_wanted)) return false;
        hit("get_single_frame");
        require_open(camera_id);
        if (frame_throw) throw AlpacaException(*frame_throw, AlpacaError::NotConnected);
        // Returns IMMEDIATELY — see rule 1 in the class comment. The real call
        // blocks for the whole exposure; a fake that did would hang the driver's
        // join of its exposure body.
        width = roi_.width;
        height = roi_.height;
        bpp = bits_;
        channels = 1;
        if (frame_width) width = *frame_width;
        if (frame_height) height = *frame_height;
        if (frame_bpp) bpp = *frame_bpp;
        if (frame_channels) channels = *frame_channels;
        if (frame_ok && buffer != nullptr) {
            const uint32_t bytes_per_px = ((bpp > 8) ? 2U : 1U) * channels;
            const uint32_t current = width * height * bytes_per_px;
            // open-astro#328: the real GetQHYCCDSingleFrame has no length
            // parameter either -- the vendor SDK trusts the caller to have
            // sized imgdata from a prior GetQHYCCDMemLength(). So do what that
            // contract assumes rather than what the fake's CURRENT state says:
            // never write more than the last get_mem_length() promised, which
            // is exactly the size the driver allocated local_buf for.
            //
            // Without this, a storm widening roi_ in the window between the
            // two calls makes this memset run past the end of a heap buffer --
            // a real out-of-bounds write, in the test double rather than in
            // the driver under test, which is the worst place to spend a day
            // root-causing an ASan report.
            const uint32_t promised = last_mem_length_;
            const uint32_t safe = (promised == 0) ? current : std::min(current, promised);
            if (frame_bytes.empty()) {
                std::memset(buffer, 0, static_cast<std::size_t>(safe));
            } else {
                std::memcpy(buffer, frame_bytes.data(), std::min(static_cast<std::size_t>(safe), frame_bytes.size()));
            }
        }
        return frame_ok;
    }

    void set_single_frame_timeout(const std::string& camera_id, uint32_t timeout_ms) override {
        hit("set_single_frame_timeout");
        require_open(camera_id);
        last_single_frame_timeout_ms = timeout_ms;
    }

    void cancel_exposure(const std::string& camera_id) override {
        hit("cancel_exposure");
        // Matches QHYSDKWrapper::cancel_exposure(): a missing/closed handle
        // is a silent no-op, not NotConnected. Deliberate on the real side --
        // this is the SDK's mechanism for interrupting a call already blocked
        // on the SAME handle from another thread, so it can't afford to throw
        // on a handle a racing close() just erased. The body is empty on BOTH
        // paths -- the fake has no in-flight exposure to interrupt -- so there
        // is deliberately no is_open() branch here: adding one would read as
        // a guard while changing nothing.
        static_cast<void>(camera_id);
    }

    bool guide(const std::string& camera_id, uint32_t qhy_direction, uint16_t duration_ms,
               const vendor::qhy::StillWanted& still_wanted = nullptr) override {
        if (!wanted("wait for guide", still_wanted)) return false;
        hit("guide");
        require_open(camera_id);
        last_guide_id = camera_id;
        last_guide_direction = qhy_direction;
        last_guide_duration_ms = duration_ms;
        // The real call blocks for the full pulse; this does only on a timing clock (rule 1).
        timing_.block_for(std::chrono::milliseconds(duration_ms));
        return true;
    }

    void control_temp(const std::string& camera_id, double target_temp_c) override {
        hit("control_temp");
        require_open(camera_id);
        if (pulled_now()) return;
        last_temp_target = target_temp_c;
        // ControlQHYCCDTemp runs a PID over many calls -- which is why the
        // driver polls it about once a second -- so the TEC approaches the
        // target rather than arriving at it (issue #390). Writing the target
        // straight into CURTEMP let a thermal test assert an instant settle
        // that hardware can never produce, and a driver that only ever reads
        // back its own setpoint would look correct here.
        //
        // The model is deliberately the simplest thing that is not instant: a
        // fixed step per call toward the target, clamped so it never
        // overshoots. `temp_settle_step_c = 0.0` restores the old instant
        // settle for a case that wants to skip the ramp.
        //
        // find(), not operator[] (issue #510): a camera modelled with no
        // CURTEMP entry has no temperature sensor, and inserting one here
        // would make it report a temperature after a single call.
        auto it = params.find(vendor::qhy::control::CURTEMP);
        if (it == params.end()) {
            return;
        }
        auto& current = it->second;
        const double delta = target_temp_c - current;
        if (temp_settle_step_c <= 0.0 || std::abs(delta) <= temp_settle_step_c) {
            current = target_temp_c;
        } else {
            current += (delta > 0.0) ? temp_settle_step_c : -temp_settle_step_c;
        }
    }

    void move_cfw(const std::string& camera_id, int position) override {
        refuse_if_left_usb(camera_id);
        hit("move_cfw");
        // Mirror the wrapper's single-digit range and validate it before
        // looking up the handle, including for a closed camera (#324, #2899).
        if (position < 0 || position > 9) {
            throw AlpacaException("Filter position out of range for QHY CFW protocol (max 9)",
                                  AlpacaError::InvalidValue);
        }
        require_open(camera_id);
        last_cfw_target = position;
        cfw_position_script.clear();
        const auto slots = params.find(vendor::qhy::control::CFWSLOTSNUM);
        const int slot_count = slots == params.end() ? 0 : static_cast<int>(slots->second);
        if (cfw_reads_per_slot <= 0 || slot_count <= 0 || position >= slot_count || cfw_position_ == position) {
            cfw_position_ = position;
            return;
        }
        // The wheel turns one way from the slot it leaves through every slot between, as GetQHYCCDCFWStatus reports
        // them (a 4 -> 3 move on the miniCam8M read 4,5,6,-1,0,1,2,3): each for cfw_reads_per_slot reads, -1 at the
        // wrap. The first reads are the slot it leaves, the stale reading failure 0001 cached.
        const int from = cfw_position_ < 0 ? 0 : cfw_position_;
        cfw_position_script.insert(cfw_position_script.end(), static_cast<std::size_t>(cfw_reads_per_slot), from);
        for (int slot = from; slot != position;) {
            slot = (slot + 1) % slot_count;
            if (slot == 0) cfw_position_script.push_back(-1);
            if (slot == position) break;
            cfw_position_script.insert(cfw_position_script.end(), static_cast<std::size_t>(cfw_reads_per_slot), slot);
        }
        cfw_position_script.push_back(position);  // the last entry repeats: the wheel is at rest
    }

    int get_cfw_position(const std::string& camera_id) override {
        refuse_if_left_usb(camera_id);
        hit("get_cfw_position");
        require_open(camera_id);
        if (cfw_position_script.empty()) {
            return cfw_position_;
        }
        cfw_position_ = cfw_position_script.front();
        if (cfw_position_script.size() > 1) {
            cfw_position_script.pop_front();  // last entry repeats forever
        }
        return cfw_position_;
    }

    uint32_t get_num_readout_modes(const std::string& camera_id) override {
        hit("get_num_readout_modes");
        require_open(camera_id);
        // Matches QHYSDKWrapper::get_num_readout_modes(): floors at 1 ("at
        // least one mode"), never reports zero.
        return effective_readout_mode_count();
    }

    std::string get_readout_mode_name(const std::string& camera_id, uint32_t mode_index) override {
        hit("get_readout_mode_name");
        require_open(camera_id);
        // Matches QHYSDKWrapper::get_readout_mode_name(): an out-of-range
        // index falls back to a synthesized "Mode N" name rather than
        // throwing -- the real SDK call just fails and the wrapper covers
        // for it, it never surfaces InvalidValue here.
        if (mode_index >= readout_modes.size()) {
            return "Mode " + std::to_string(mode_index);
        }
        return readout_modes[mode_index];
    }

    void set_readout_mode(const std::string& camera_id, uint32_t mode_index) override {
        hit("set_readout_mode");
        require_open(camera_id);
        // Matches QHYSDKWrapper::set_readout_mode(): an out-of-range index is
        // an SDK call failure, which check_result() turns into
        // DriverException -- not InvalidValue. Ranged against the SAME
        // floored count get_num_readout_modes() reports, not against
        // readout_modes.size(): otherwise an empty list advertises one mode
        // and then rejects index 0, which no real camera does.
        if (mode_index >= effective_readout_mode_count()) {
            throw AlpacaException("fake: SetQHYCCDReadMode failed (index out of range)", AlpacaError::DriverException);
        }
        readout_mode_ = mode_index;
    }
    // The mode the camera runs, kept over a close and a new open, and the one it ran at the last get_chip_info().
    uint32_t readout_mode() const { return readout_mode_; }
    uint32_t mode_at_last_chip_info() const { return mode_at_last_chip_info_; }

    std::string get_sdk_version() override {
        hit("get_sdk_version");
        return sdk_version;
    }

private:
    struct ROI {
        uint32_t start_x{};
        uint32_t start_y{};
        uint32_t width{64};
        uint32_t height{48};
    };

    // A std::mutex has no move constructor, so the naive `std::mutex
    // calls_mutex;` member would make FakeQHYSDK non-movable -- and
    // test_qhy_fake_sdk.cpp's own static_assert, plus every helper that
    // builds a fake and returns it by value, depends on movability. A
    // std::unique_ptr<Sync> wrapper would restore movability but leaves the
    // moved-from object's sync_ null, so a stray hit()/call_count() on it
    // (a caller holding a moved-from fake past the move, say) segfaults
    // instead of misbehaving loudly. Sync's own hand-written move
    // constructor sidesteps both: a mutex has nothing to transfer, so moving
    // one re-defaults a fresh mutex in place and carries only failing_fn
    // across, and the moved-from object stays fully usable.
    struct Sync {
        mutable std::mutex calls_mutex;
        bool pulled = false;
        bool other_replugged = false;
        bool replugged = false;
        bool no_usb_snapshot = false;
        int cfw_refused = 0;
        std::string removing_fn;
        std::string failing_fn;  // fail_from(), guarded by calls_mutex

        Sync() = default;
        Sync(Sync&& other) noexcept { *this = std::move(other); }
        Sync& operator=(Sync&& other) noexcept {
            if (this != &other) {
                std::scoped_lock lock(calls_mutex, other.calls_mutex);
                failing_fn = std::move(other.failing_fn);
            }
            return *this;
        }
        Sync(const Sync&) = delete;
        Sync& operator=(const Sync&) = delete;
    };
    Sync sync_;

    // Caller holds calls_mutex.
    bool left_usb_locked() const {
        return (sync_.pulled || sync_.replugged) && !sync_.no_usb_snapshot && !sync_.other_replugged;
    }

    // The wrapper's wheel calls ask its sysfs snapshot before the SDK (#3878): a camera that left USB is NotConnected
    // with no SDK call, so hit() does not count it.
    void refuse_if_left_usb(const std::string& camera_id) {
        std::lock_guard<std::mutex> lock(sync_.calls_mutex);
        if (left_usb_locked()) {
            ++sync_.cfw_refused;
            throw AlpacaException(vendor::qhy::detail::left_usb_reason(camera_id), AlpacaError::NotConnected);
        }
    }

    // The old handle's calls answer the same way after a pull and after a pull and replug (#3688).
    bool pulled_now() {
        std::lock_guard<std::mutex> lock(sync_.calls_mutex);
        return sync_.pulled || sync_.replugged;
    }

    // The wrapper's wait for its call mutex, then its StillWanted check. before_call sees the wait under its own name,
    // so a case can hold a call there; a call that is no longer wanted is not counted as made (#3910).
    bool wanted(const char* wait, const vendor::qhy::StillWanted& still_wanted) {
        if (before_call) before_call(wait);
        return !still_wanted || still_wanted();
    }

    void hit(const char* fn) {
        {
            std::lock_guard<std::mutex> lock(sync_.calls_mutex);
            ++calls[fn];
        }
        // open-astro#339: the ONE deliberate way to make a fake method block.
        // Left null by every ordinary test, so the "no fake method may block"
        // rule still holds; a case that sets it is opting into a violation in
        // order to prove something about it -- that LockedQHYSDK's watchdog
        // notices, or that cancel_exposure still gets through while another
        // forward holds the mutex. Read without calls_mutex on purpose: a
        // hook that blocks must not also hold the ledger lock.
        if (before_call) {
            before_call(fn);
        }
        bool failing = false;
        {
            std::lock_guard<std::mutex> lock(sync_.calls_mutex);
            failing = sync_.failing_fn == fn ||
                      ((sync_.pulled || sync_.replugged) && std::string_view(fn) != "enumerate_cameras" &&
                       std::string_view(fn) != "camera_replugged" && std::string_view(fn) != "camera_left_usb" &&
                       std::string_view(fn) != "is_camera_listed" && std::string_view(fn) != "close_camera" &&
                       std::string_view(fn) != "is_control_available" && std::string_view(fn) != "control_temp" &&
                       std::string_view(fn) != "get_param_range");
        }
        if (failing || throw_from.count(fn) != 0) {
            throw AlpacaException(std::string("fake: injected failure in ") + fn, AlpacaError::DriverException);
        }
        bool removing = false;
        {
            std::lock_guard<std::mutex> lock(sync_.calls_mutex);
            removing = !sync_.removing_fn.empty() && sync_.removing_fn == fn;
        }
        if (removing) {
            throw AlpacaException(std::string(fn) + " failed (code=0xfffffffd)", AlpacaError::NotConnected);
        }
        if (remove_from.count(fn) != 0) {
            throw AlpacaException(std::string(fn) + " failed (code=0xfffffffd)", AlpacaError::NotConnected);
        }
    }

    void require_resource() const {
        if (!sdk_resource_available) {
            throw AlpacaException("QHY SDK resource not initialized", AlpacaError::DriverException);
        }
    }

    // The mode count every readout-mode method ranges against: the real SDK
    // never reports zero modes, so an empty `readout_modes` still means one.
    // Keeping this in one place is what stops get_num_readout_modes() and
    // set_readout_mode() from disagreeing about whether index 0 is valid.
    uint32_t effective_readout_mode_count() const {
        return std::max<uint32_t>(1, static_cast<uint32_t>(readout_modes.size()));
    }

    bool is_open(const std::string& camera_id) const {
        auto it = ref_counts_.find(camera_id);
        return it != ref_counts_.end() && it->second > 0;
    }

    void require_open(const std::string& camera_id) const {
        if (!is_open(camera_id)) {
            throw AlpacaException("QHY camera not open: " + camera_id, AlpacaError::NotConnected);
        }
    }

    bool known_id(const std::string& id) const {
        for (const auto& cam : cameras) {
            if (cam.camera_id == id) {
                return true;
            }
        }
        return false;
    }

    std::map<std::string, int> ref_counts_;
    std::map<std::string, std::shared_ptr<std::atomic<bool>>> exposure_workers_;
    std::map<std::string, std::shared_ptr<std::atomic<bool>>> cooler_off_workers_;
    // open-astro#328: the frame size the most recent get_mem_length() promised.
    // A plain member, guarded exactly as roi_ and bits_ are: every seam test
    // reaches this fake through LockedQHYSDK, which serialises the ordinary
    // forwards through its one mutex_ -- cancel_exposure() takes its own
    // cancel_mutex_ (#339) and get_sdk_version() its own version_mutex_
    // (#1646); the cancel body touches no member at all, and get_sdk_version()
    // reads only sdk_version (set at construction) plus the calls_mutex-guarded
    // hit() counter -- so both the write here and the read in
    // get_single_frame() are already mutually exclusive. Making it atomic
    // would buy nothing and would cost FakeQHYSDK its move constructor, which
    // the default_camera()/make_fake() factories return by value.
    uint32_t last_mem_length_ = 0;
    // The exposure and guide timing (#2693), guarded like last_mem_length_; cancel_exposure() does not touch it.
    FakeTimedCompletion timing_;
    ROI roi_{};
    uint32_t wbin_ = 1;
    uint32_t hbin_ = 1;
    uint32_t bits_ = 16;
    uint32_t readout_mode_ = 0;
    uint32_t mode_at_last_chip_info_ = 0;
    int cfw_position_ = 0;
};

}  // namespace alpacacore::test
