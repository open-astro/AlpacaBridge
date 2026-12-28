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
#include <alpacacore/util/usb_replug.h>
#include <alpacacore/vendor/qhy/detail/qhy_enumeration.h>
#include <alpacacore/vendor/qhy/detail/qhy_unplug_gate.h>
#include <alpacacore/vendor/qhy/qhy_sdk_wrapper.h>

// QHY SDK headers — only included in this translation unit
#define __CPP_MODE__ 1
#include <dlfcn.h>
#include <qhyccd.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>

// The SDK's libusb context for hotplug events only (libqhyccd exports it; its cameras are opened on another one).
extern "C" libusb_context* libqhyccd_hotplug_context;

namespace alpacacore::vendor::qhy {

namespace detail {

LibusbCalls loaded_libusb() {
    LibusbCalls calls;
    void* library = dlopen("libusb-1.0.so.0", RTLD_LAZY | RTLD_NOLOAD);
    if (library == nullptr) {
        return calls;
    }
    const auto find = [library](auto& call, const char* name) {
        call = reinterpret_cast<std::remove_reference_t<decltype(call)>>(dlsym(library, name));
    };
    find(calls.register_callback, "libusb_hotplug_register_callback");
    find(calls.deregister_callback, "libusb_hotplug_deregister_callback");
    find(calls.get_device, "libusb_get_device");
    find(calls.get_bus_number, "libusb_get_bus_number");
    find(calls.get_device_address, "libusb_get_device_address");
    return calls;  // the reference on the library is kept: libqhyccd holds it for the life of the process anyway
}

}  // namespace detail

namespace {

// Process-wide and never destroyed: the SDK's hotplug thread can still be in a callback at exit.
struct Unplug {
    detail::UnplugGate gate;
    detail::LibusbCalls libusb;
    QHYUnplugLimits limits;
};
Unplug& unplug() {
    static auto* const state = new Unplug;
    return *state;
}

int LIBUSB_CALL on_usb_left(libusb_context* /*context*/, libusb_device* device, libusb_hotplug_event /*event*/,
                            void* /*user_data*/) {
    auto& [gate, libusb, limits] = unplug();
    const auto cancel_frame = [](void* handle) { CancelQHYCCDExposingAndReadout(handle); };
    if (!gate.device_left(libusb.address_of(device), limits.calls, cancel_frame)) {
        ALPACA_LOG_WARN("QHY",
                        "A USB device was unplugged and a QHY SDK call does not return; the SDK now goes on, and "
                        "releases the camera under the call if it was a QHY camera");
    }
    return 0;  // stay registered
}

void on_sdk_torn_down(char* id) { unplug().gate.torn_down(id); }

std::string failure_text(uint32_t ret, const char* context) {
    std::ostringstream oss;
    oss << context << " failed (code=0x" << std::hex << ret << ")";
    return oss.str();
}

// Issue #1985, #3254: the removal code (QHYCCD_ERROR_DEVICELOSE) is the one answer that means the camera is gone
// (decision 0009 point 2(a)), so every call that reports a code throws NotConnected for it, for the camera and wheel
// drivers to treat as a lost link; any other code is a DriverException.
// QHYCCD's USB vendor ID, as sysfs spells idVendor (#3688).
constexpr std::string_view kQhyUsbVendorId = "1618";

constexpr uint32_t kDeviceLost = static_cast<uint32_t>(QHYCCD_ERROR_DEVICELOSE);

void throw_if_device_lost(uint32_t ret, const char* context) {
    if (ret == kDeviceLost) {
        throw AlpacaException(failure_text(ret, context), AlpacaError::NotConnected);
    }
}

void check_result(uint32_t ret, const char* context) {
    if (ret != QHYCCD_SUCCESS) {
        throw_if_device_lost(ret, context);
        throw AlpacaException(failure_text(ret, context), AlpacaError::DriverException);
    }
}

// OpenQHYCCD answers libusb's own handle (the scan stores what libusb_open gave it), except for the SDK's simulated
// camera and its array cameras (all-zero serial number): those get an object pointer or a constant (disassembly of
// 26.07.28.10), which libusb must not be asked about.
bool has_usb_handle(const std::string& camera_id, qhyccd_handle* handle) {
    return !camera_id.ends_with("-00000000000000000") && GetQHYCCDType(handle) != DEVICETYPE_QHY_DEMO;
}

} // namespace

// ────────────────────────────────────────────────────────────────────────────
// Impl
// ────────────────────────────────────────────────────────────────────────────

class QHYSDKWrapper::Impl {
public:
    // One owner at a time for the SDK's camera table: InitQHYCCDResource, a scan, a model lookup, an open and a close
    // hold it across their SDK calls, so no two of them overlap. The exception is a deferred close: when a call on the
    // handle still runs at the last close_camera(), CloseQHYCCD runs without this lock, on that call's thread, when the
    // call returns, and can overlap any of them. Taken before `mutex`, never by a call on an open camera, which would
    // then wait for another camera's connect (#3922).
    std::mutex table_mutex;
    // The short lock of `handles` and the worker flags. The one SDK call under it is cancel_exposure()'s, which returns
    // at once.
    mutable std::mutex mutex;
    // shared_ptr, not a raw pointer: a handful of calls (control_temp,
    // set_param, get_single_frame) release `mutex` before making their
    // blocking SDK call, so a concurrent close_camera() erasing the map
    // entry must not invalidate a handle those calls are still using
    // (ConformU finding: SetQHYCCDParam(MANULPWM) and ControlQHYCCDTemp can
    // both run long enough on real hardware for a disconnect to legitimately
    // give up waiting and move on). The deleter runs CloseQHYCCD only when
    // the LAST reference drops -- ours in this map, or a copy still held by
    // one of those in-flight blocking calls -- so the physical close is
    // deferred rather than racing a call that's still using the handle.
    //
    // open_count on top of that: some QHY cameras (e.g. miniCam8M) have an
    // integrated CFW controlled through the SAME physical handle as the
    // camera. The camera driver and the filter wheel driver each call
    // open_camera()/close_camera() independently for the same camera_id;
    // open_count lets the first opener's OpenQHYCCD stay live and shared
    // while either owner is connected, and only the last owner's
    // close_camera() actually erases the entry (mirrors ToupTek's
    // open_shared_by_id/close_shared for its camera+thermal-switch pairing).
    struct SharedHandle {
        std::shared_ptr<qhyccd_handle> handle;
        int open_count{0};
        // Serialises EVERY SDK call against this specific handle (see
        // get_handle_ref() below) -- real miniCam8M hardware showed that a
        // GetQHYCCDSingleFrame stuck mid-transfer doesn't just leave its own
        // call hanging: a concurrent call from another thread on the SAME
        // handle -- even a normally-instant register read like
        // GetQHYCCDParam -- also hangs forever, presumably because the wedged
        // handle's internal USB session state blocks any further traffic on
        // it, not just the specific transfer in flight. Serialising with a
        // real mutex, instead of relying on every caller to separately check
        // an "exposing" flag, means a caller now waits its turn (bounded by
        // however long the download takes) instead of the request itself
        // vanishing into an unbounded hang. shared_ptr, not embedded by
        // value: callers keep a copy alive across their SDK call (mirroring
        // the `handle` shared_ptr immediately below), so a concurrent
        // close_camera() erasing this map entry can't destroy a mutex a
        // waiting/held caller still needs.
        std::shared_ptr<std::mutex> call_mutex{std::make_shared<std::mutex>()};
        // This physical open, for the unplug gate (#3878).
        std::shared_ptr<detail::UnplugGate::Open> usb{nullptr};
    };
    std::unordered_map<std::string, SharedHandle> handles;
    // The QHY USB devices on the bus at each open handle's OpenQHYCCD, with their device numbers (#3688):
    // camera_replugged() and camera_left_usb() compare them. Taken at the fresh open only (a shared reopen keeps the
    // first plug's) and dropped with the handle's entry. Guarded by usb_mutex, a leaf never held around an SDK call:
    // the wheel's idle check reads this from a Position read that must not wait behind a connect (decision 0016,
    // #3878).
    mutable std::mutex usb_mutex;
    struct UsbAtOpen {
        util::UsbDevnumSnapshot snapshot;
        std::shared_ptr<detail::UnplugGate::Open> open;
    };
    std::unordered_map<std::string, UsbAtOpen> usb_at_open;
    // Our unplug callback on the SDK's hotplug context (#3878). Guarded by `table_mutex`.
    std::optional<libusb_hotplug_callback_handle> unplug_callback;
    bool unplug_warned{false};  // one WARN for a host without the callback, not one per scan. Guarded by `table_mutex`.
    // Where the snapshots read sysfs; set_sysfs_root_for_testing() moves it to a tree a test builds. Guarded by
    // `table_mutex`.
    std::filesystem::path sysfs_root{"/sys"};
    // Deliberately a SEPARATE map from `handles` above, not a field on
    // SharedHandle: close_camera() erases the handles entry once the last
    // owner releases it, but that's exactly the moment an exposure still in
    // flight needs to keep being visible to the NEXT open_camera() call
    // (review finding on PR #201 -- an exposure call outliving the handle-map
    // entry would let the camera driver OR the paired CFW driver reconnecting
    // afterward open a second, independent physical handle while the old one
    // is still potentially in flight; since #1736 the camera driver joins its
    // exposure body before it closes, so this is a backstop). Entries are never erased --
    // there are only ever one or two camera_ids per process, so this isn't
    // a real growth concern, and erasing on a clean return would just
    // reintroduce a window to get it wrong.
    std::unordered_map<std::string, std::shared_ptr<std::atomic<bool>>> exposure_worker_flags;
    std::unordered_map<std::string, std::shared_ptr<std::atomic<bool>>> cooler_off_worker_flags;
    mutable bool resource_initialized{false};
    mutable bool resource_init_attempted{false};
    // Filled on successful init. Guarded by its own leaf mutex, not `table_mutex`:
    // open_camera() holds that across the whole USB open, and the SDK
    // version hook must not wait behind a connect (open-astro#1646). Never
    // held while taking another lock.
    mutable std::mutex sdk_version_mutex;
    mutable std::string sdk_version_cache;

    Impl() {
        // Deliberately NO libqhyccd call here — not even the debug-output
        // suppression: the FIRST call into the library spawns the SDK's
        // PnpEventListenerThread, which calls
        // libusb_hotplug_register_callback on the libusb context even when
        // libusb_init failed — a segfault on any host without a working USB
        // stack (verified: USB-less sandbox, backtrace through
        // PnpEventListenerThread -> libusb_hotplug_register_callback ->
        // pthread_mutex_lock on garbage). Constructing the wrapper happens on
        // configure/management paths (e.g. a configureddevices poll reading
        // the SDK version), which must never crash the server; the resource
        // comes up lazily on the first real camera operation (see
        // ensure_resource), i.e. at connect, where a user is actively
        // attaching hardware.
    }

    ~Impl() {
        // Each shared_ptr's deleter calls CloseQHYCCD; clearing the map drops
        // our reference on all of them (any still held by an in-flight
        // blocking call keeps that specific handle alive a little longer,
        // which is fine -- the process is tearing down either way).
        handles.clear();

        if (resource_initialized) {
            ReleaseQHYCCDResource();
        }
    }

    std::shared_ptr<qhyccd_handle> get_handle(const std::string& camera_id) const {
        auto it = handles.find(camera_id);
        if (it == handles.end() || !it->second.handle) {
            throw AlpacaException("QHY camera not open: " + camera_id, AlpacaError::NotConnected);
        }
        return it->second.handle;
    }

    struct HandleRef {
        std::shared_ptr<qhyccd_handle> handle;
        std::shared_ptr<std::mutex> call_mutex;
        std::shared_ptr<detail::UnplugGate::Open> usb;
    };

    // One SDK call on a camera's handle: the per-handle lock, and the unplug gate, which refuses a camera that has left
    // USB and holds the SDK's own teardown of it off until this call returns (#3878). Taken after the lock: a call can
    // wait there behind a frame download, and the unplug can land in that wait.
    class HandleCall {
    public:
        HandleCall(const HandleRef& ref, const std::string& camera_id)
            : lock_(*ref.call_mutex), call_(unplug().gate.enter(ref.usb)) {
            if (!call_) {
                throw AlpacaException(detail::left_usb_reason(camera_id), AlpacaError::NotConnected);
            }
        }

    private:
        std::lock_guard<std::mutex> lock_;
        detail::UnplugGate::Call call_;
    };

    // Registers our unplug callback on the SDK's hotplug context. libusb runs the newest callback first (1.0.26 to
    // 1.0.28), so ours runs before the SDK's, which its listener thread registered at InitQHYCCDResource (that call
    // sleeps 1 s after it starts the thread). Called before each physical open, so the callback is newest even when the
    // listener was slow to start. Any vendor: the SDK opens cameras under others than 1618, and the gate matches the
    // device by its address. Without the callback (no libusb, or a refused registration) nothing is refused and an
    // unplug is found from sysfs, as before. The caller holds `table_mutex`.
    void watch_unplug() {
        const auto warn = [this](const std::string& why) {
            if (!std::exchange(unplug_warned, true)) {
                ALPACA_LOG_WARN("QHY", why + "; unplugging a camera during a call can crash");
            }
        };
        auto& libusb = unplug().libusb;
        if (!libusb.complete()) {
            libusb = detail::loaded_libusb();
        }
        if (!libusb.complete() || libqhyccd_hotplug_context == nullptr) {
            warn("libusb hotplug is not available");
            return;
        }
        libusb_hotplug_callback_handle handle = 0;
        const int result =
            libusb.register_callback(libqhyccd_hotplug_context, LIBUSB_HOTPLUG_EVENT_DEVICE_LEFT,
                                     LIBUSB_HOTPLUG_NO_FLAGS, LIBUSB_HOTPLUG_MATCH_ANY, LIBUSB_HOTPLUG_MATCH_ANY,
                                     LIBUSB_HOTPLUG_MATCH_ANY, on_usb_left, nullptr, &handle);
        if (result != LIBUSB_SUCCESS) {
            warn("libusb refused the unplug callback (" + std::to_string(result) + ")");
            return;
        }
        RegisterPnpEventOut(on_sdk_torn_down);
        if (unplug_callback) {
            libusb.deregister_callback(libqhyccd_hotplug_context, *unplug_callback);
        }
        unplug_callback = handle;
    }

    // A call that reads or changes the SDK's camera table. The caller holds `table_mutex`.
    detail::UnplugGate::Call enter_table() {
        if (!unplug_callback) watch_unplug();
        return unplug().gate.enter_table(unplug().limits.teardown);
    }

    // Fetch both the handle and its per-handle call_mutex under the (brief)
    // bookkeeping lock, then release it -- callers lock *call_mutex
    // themselves for the actual SDK call, so this map lookup never sits
    // behind (or blocks) a call already in flight on some OTHER handle.
    // Issue #3878: a wheel call on a camera that left USB is refused before it reaches the SDK. libqhyccd 26.07.28.10
    // crashed the server (SIGSEGV in GetQHYCCDCFWStatus -> vendRXD_Ex) when a pull landed during a wheel status read
    // (rig, miniCam8M, 2 of 2 pulls), and its calls on a pulled camera answer only the generic error, never the
    // removal code. Reads the gate and sysfs only. A pull during the call is not seen here: the gate holds it off. Asks
    // for every recorded device: no call failed here, so another QHY camera's replug must not refuse this wheel, and a
    // shared reopen keeps the first open's snapshot, so it would refuse it until the paired camera disconnected too.
    bool left_usb(const std::string& camera_id) const {
        std::lock_guard<std::mutex> lock(usb_mutex);
        const auto it = usb_at_open.find(camera_id);
        return it != usb_at_open.end() && (unplug().gate.left(it->second.open) || it->second.snapshot.all_changed());
    }

    // After a failed call: any recorded device gone or renumbered (#3688).
    bool any_replugged(const std::string& camera_id) const {
        std::lock_guard<std::mutex> lock(usb_mutex);
        const auto it = usb_at_open.find(camera_id);
        return it != usb_at_open.end() && (unplug().gate.left(it->second.open) || it->second.snapshot.changed());
    }

    void refuse_if_left_usb(const std::string& camera_id) const {
        if (left_usb(camera_id)) {
            throw AlpacaException(detail::left_usb_reason(camera_id), AlpacaError::NotConnected);
        }
    }

    HandleRef get_handle_ref(const std::string& camera_id) const {
        std::lock_guard<std::mutex> lock(mutex);
        auto it = handles.find(camera_id);
        if (it == handles.end() || !it->second.handle) {
            throw AlpacaException("QHY camera not open: " + camera_id, AlpacaError::NotConnected);
        }
        return HandleRef{it->second.handle, it->second.call_mutex, it->second.usb};
    }

    // Lazy one-shot init (see the constructor comment for why). Callers hold
    // `table_mutex`, which serializes the attempt.
    void ensure_resource() const {
        if (!resource_init_attempted) {
            resource_init_attempted = true;
            // Suppress SDK debug output first (this is the point where the
            // library may spawn its listener thread — see the ctor comment).
            EnableQHYCCDMessage(false);
            EnableQHYCCDLogFile(false);
            const auto started = std::chrono::steady_clock::now();
            const uint32_t result = InitQHYCCDResource();
            resource_initialized = (result == QHYCCD_SUCCESS);
            const auto elapsed =
                std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - started);
            ALPACA_LOG_DEBUG("QHY", "InitQHYCCDResource returned " + detail::sdk_result(result) + " in " +
                                        std::to_string(elapsed.count()) + " ms");
            if (resource_initialized) {
                uint32_t year = 0, month = 0, day = 0, subday = 0;
                if (GetQHYCCDSDKVersion(&year, &month, &day, &subday) == QHYCCD_SUCCESS) {
                    std::ostringstream oss;
                    oss << year << "." << std::setw(2) << std::setfill('0') << month << "." << std::setw(2)
                        << std::setfill('0') << day << "." << subday;
                    std::lock_guard<std::mutex> version_lock(sdk_version_mutex);
                    sdk_version_cache = oss.str();
                }
            } else {
                ALPACA_LOG_WARN("QHY", "InitQHYCCDResource failed: " + detail::sdk_result(result));
            }
        }
        if (!resource_initialized) {
            throw AlpacaException("QHY SDK resource not initialized", AlpacaError::DriverException);
        }
    }
};

// ────────────────────────────────────────────────────────────────────────────
// Singleton
// ────────────────────────────────────────────────────────────────────────────

QHYSDKWrapper& QHYSDKWrapper::instance() {
    static QHYSDKWrapper instance;
    return instance;
}

QHYSDKWrapper::QHYSDKWrapper()
    : pimpl_(std::make_unique<Impl>()) {}

QHYSDKWrapper::~QHYSDKWrapper() = default;

// ────────────────────────────────────────────────────────────────────────────
// Enumeration
// ────────────────────────────────────────────────────────────────────────────

std::vector<QHYCameraInfo> QHYSDKWrapper::enumerate_cameras() {
    std::lock_guard<std::mutex> table_lock(pimpl_->table_mutex);
    pimpl_->ensure_resource();
    const auto table = pimpl_->enter_table();
    std::size_t open_handles = 0;
    {
        std::lock_guard<std::mutex> lock(pimpl_->mutex);
        open_handles = pimpl_->handles.size();
    }

    static_assert(QHYCCD_SUCCESS == 0);
    static_assert(QHYCCD_ERROR == 0xffffffffU);
    return detail::enumerate_cameras(ScanQHYCCD, GetQHYCCDId, GetQHYCCDModel, open_handles);
}

bool QHYSDKWrapper::is_camera_listed(const std::string& camera_id) {
    std::lock_guard<std::mutex> table_lock(pimpl_->table_mutex);
    pimpl_->ensure_resource();
    const auto table = pimpl_->enter_table();
    return detail::camera_listed(ScanQHYCCD, GetQHYCCDId, camera_id);
}

bool QHYSDKWrapper::camera_replugged(const std::string& camera_id) { return pimpl_->any_replugged(camera_id); }

bool QHYSDKWrapper::camera_left_usb(const std::string& camera_id) { return pimpl_->left_usb(camera_id); }

void QHYSDKWrapper::set_libusb_for_testing(const detail::LibusbCalls& calls, const QHYUnplugLimits& limits) {
    std::lock_guard<std::mutex> table_lock(pimpl_->table_mutex);
    unplug().libusb = calls;
    unplug().limits = limits;
    pimpl_->unplug_callback.reset();
    pimpl_->unplug_warned = false;
}

void QHYSDKWrapper::set_sysfs_root_for_testing(const std::filesystem::path& root) {
    std::lock_guard<std::mutex> table_lock(pimpl_->table_mutex);
    pimpl_->sysfs_root = root;
}

bool QHYSDKWrapper::get_camera_model(const std::string& camera_id, std::string& model) {
    std::lock_guard<std::mutex> table_lock(pimpl_->table_mutex);
    pimpl_->ensure_resource();
    const auto table = pimpl_->enter_table();

    char id_buf[64] = {};
    std::strncpy(id_buf, camera_id.c_str(), sizeof(id_buf) - 1);

    char model_buf[64] = {};
    if (GetQHYCCDModel(id_buf, model_buf) == QHYCCD_SUCCESS) {
        model = std::string(model_buf);
        return true;
    }
    return false;
}

// ────────────────────────────────────────────────────────────────────────────
// Lifecycle
// ────────────────────────────────────────────────────────────────────────────

void QHYSDKWrapper::open_camera(const std::string& camera_id) {
    std::lock_guard<std::mutex> table_lock(pimpl_->table_mutex);
    pimpl_->ensure_resource();

    // Shared open: if another owner (camera driver or CFW driver) already
    // has this id open, just bump the ref count onto the SAME handle instead
    // of erasing and re-opening -- a second OpenQHYCCD on an id that's
    // already open would either fail or hand back an independent handle the
    // SDK doesn't expect two live owners for.
    //
    // Accepted trade-off (matches ToupTek's open_shared_by_id): this means a
    // reconnect no longer self-heals a stale handle left by an unplug/replug
    // while a second owner is still connected -- e.g. camera + CFW both
    // connected, USB drops and re-enumerates, user reconnects only the
    // camera; the reused handle is dead until *every* owner disconnects and
    // reconnects. No liveness check on reuse: the integrated wheel finds a pull
    // from the USB snapshot on its next Position read and releases its count
    // (#3526), so a Connect of the camera alone then opens a fresh handle. A
    // wheel nobody reads keeps the dead handle until it is read or disconnected.
    {
        std::lock_guard<std::mutex> lock(pimpl_->mutex);
        const auto cooler = pimpl_->cooler_off_worker_flags.find(camera_id);
        if (cooler != pimpl_->cooler_off_worker_flags.end() && cooler->second->load()) {
            throw AlpacaException("Camera cooler OFF is still finishing; try again shortly",
                                  AlpacaError::InvalidOperation);
        }
        auto it = pimpl_->handles.find(camera_id);
        if (it != pimpl_->handles.end() && it->second.open_count > 0) {
            ++it->second.open_count;
            return;
        }

        // No live handle to reuse -- about to OpenQHYCCD() a fresh one. Refuse
        // if a prior exposure for this id might still be inside the SDK (its
        // registered flag is still true): it could be blocked inside
        // GetQHYCCDSingleFrame on the OLD handle even though close_camera()
        // already erased the entry above. Opening a second, independent handle to
        // the same physical USB device while that call is in flight is undefined
        // territory for the vendor SDK -- and reachable through EITHER the
        // camera driver reconnecting OR the paired CFW driver reconnecting
        // independently, since both call this same function for the same id
        // (review finding on PR #201).
        auto flag_it = pimpl_->exposure_worker_flags.find(camera_id);
        if (flag_it != pimpl_->exposure_worker_flags.end() && flag_it->second && flag_it->second->load()) {
            throw AlpacaException(
                "Camera cannot reopen while a previous exposure download is still finishing; try again shortly",
                AlpacaError::InvalidOperation);
        }
    }

    char id_buf[64] = {};
    std::strncpy(id_buf, camera_id.c_str(), sizeof(id_buf) - 1);

    pimpl_->watch_unplug();
    const auto table = pimpl_->enter_table();
    qhyccd_handle* raw_handle = OpenQHYCCD(id_buf);
    if (raw_handle == nullptr) {
        throw AlpacaException("Failed to open QHY camera: " + camera_id, AlpacaError::DriverException);
    }

    // Single frame mode
    uint32_t ret = SetQHYCCDStreamMode(raw_handle, 0);
    if (ret != QHYCCD_SUCCESS) {
        CloseQHYCCD(raw_handle);
        throw AlpacaException("Failed to set QHY stream mode for: " + camera_id, AlpacaError::DriverException);
    }

    auto open = std::make_shared<detail::UnplugGate::Open>();
    open->camera_id = camera_id;
    open->handle = raw_handle;
    if (pimpl_->unplug_callback && has_usb_handle(camera_id, raw_handle)) {
        const auto& libusb = unplug().libusb;
        open->address = libusb.address_of(libusb.get_device(static_cast<libusb_device_handle*>(raw_handle)));
    }
    unplug().gate.add(open);

    const auto close_handle = [open](qhyccd_handle* h) {
        const auto call = unplug().gate.enter_close(open, unplug().limits.teardown);
        if (!call) {
            return;  // the SDK closed and released the unplugged camera itself; its handle no longer exists
        }
        try {
            CloseQHYCCD(h);
        } catch (...) {  // NOLINT(bugprone-empty-catch): best-effort close in teardown
            // Nothing to recover here.
        }
    };
    Impl::SharedHandle entry{std::shared_ptr<qhyccd_handle>(raw_handle, close_handle), 1};
    entry.usb = open;
    auto snapshot = util::UsbDevnumSnapshot::take(pimpl_->sysfs_root, kQhyUsbVendorId);
    {
        std::lock_guard<std::mutex> usb_lock(pimpl_->usb_mutex);
        pimpl_->usb_at_open[camera_id] = {std::move(snapshot), std::move(open)};
    }
    std::lock_guard<std::mutex> lock(pimpl_->mutex);
    pimpl_->handles[camera_id] = std::move(entry);
}

void QHYSDKWrapper::init_camera(const std::string& camera_id) {
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    check_result(InitQHYCCD(ref.handle.get()), "InitQHYCCD");
}

void QHYSDKWrapper::close_camera(const std::string& camera_id) {
    std::lock_guard<std::mutex> table_lock(pimpl_->table_mutex);
    // Last owner: take the entry out of the map, don't call CloseQHYCCD directly. The
    // shared_ptr deleter runs it once the last reference drops. If control_temp()/
    // set_param()/get_single_frame() are mid-call on this handle right now (they hold
    // their own copy), dropping `closing` only drops OUR reference; the actual hardware
    // close is deferred until that in-flight call returns and its copy goes
    // out of scope, instead of racing it. `closing` outlives the `mutex` scope, so a
    // slow CloseQHYCCD here holds only `table_mutex`, and a deferred one holds neither (#3922).
    Impl::SharedHandle closing;
    {
        std::lock_guard<std::mutex> lock(pimpl_->mutex);
        auto it = pimpl_->handles.find(camera_id);
        if (it == pimpl_->handles.end()) {
            return;  // not open -- idempotent
        }
        if (it->second.open_count > 1) {
            --it->second.open_count;  // another owner (camera or CFW) still has it open
            return;
        }
        closing = std::move(it->second);
        pimpl_->handles.erase(it);
    }
    std::lock_guard<std::mutex> usb_lock(pimpl_->usb_mutex);
    pimpl_->usb_at_open.erase(camera_id);
}

void QHYSDKWrapper::register_exposure_worker(const std::string& camera_id,
                                             std::shared_ptr<std::atomic<bool>> running_flag) {
    std::lock_guard<std::mutex> lock(pimpl_->mutex);
    pimpl_->exposure_worker_flags[camera_id] = std::move(running_flag);
}

CoolerOffAction QHYSDKWrapper::prepare_cooler_off(const std::string& camera_id,
                                                  std::shared_ptr<std::atomic<bool>> running_flag) {
    auto ref = pimpl_->get_handle_ref(camera_id);
    {
        std::lock_guard<std::mutex> lock(pimpl_->mutex);
        pimpl_->cooler_off_worker_flags[camera_id] = std::move(running_flag);
    }
    return [ref = std::move(ref), camera_id] {
        const Impl::HandleCall call(ref, camera_id);
        check_result(SetQHYCCDParam(ref.handle.get(), CONTROL_MANULPWM, 0.0), "SetQHYCCDParam(MANULPWM,0)");
    };
}

// ────────────────────────────────────────────────────────────────────────────
// Chip info
// ────────────────────────────────────────────────────────────────────────────

bool QHYSDKWrapper::get_chip_info(const std::string& camera_id, QHYCameraInfo& info) {
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    qhyccd_handle* handle = ref.handle.get();

    double chipw = 0.0, chiph = 0.0;
    uint32_t imagew = 0, imageh = 0;
    double pixelw = 0.0, pixelh = 0.0;
    uint32_t bpp = 0;

    uint32_t ret = GetQHYCCDChipInfo(handle, &chipw, &chiph,
                                     &imagew, &imageh,
                                     &pixelw, &pixelh, &bpp);
    if (ret != QHYCCD_SUCCESS) {
        return false;
    }

    info.camera_id       = camera_id;
    info.max_width       = imagew;
    info.max_height      = imageh;
    info.pixel_size_x_um = pixelw;
    info.pixel_size_y_um = pixelh;
    info.bpp             = bpp;

    // Color detection.
    // IsQHYCCDControlAvailable(handle, CAM_IS_COLOR) returns the BAYER_ID enum
    // (BAYER_GB=1, BAYER_GR=2, BAYER_BG=3, BAYER_RG=4) for color cameras, or
    // QHYCCD_ERROR (0xFFFFFFFF) for monochrome cameras.  Comparing to
    // QHYCCD_SUCCESS (0) would always yield false — check against QHYCCD_ERROR.
    uint32_t bayer = IsQHYCCDControlAvailable(handle, CAM_IS_COLOR);
    info.is_color      = (bayer != QHYCCD_ERROR);
    info.bayer_pattern = info.is_color ? bayer : 0u;

    // Cooler detection
    info.has_cooler = (IsQHYCCDControlAvailable(handle, CONTROL_COOLER) == QHYCCD_SUCCESS);

    // ST-4 guide port detection
    info.has_st4_port = (IsQHYCCDControlAvailable(handle, CONTROL_ST4PORT) == QHYCCD_SUCCESS);

    // Mechanical shutter detection
    info.has_shutter = (IsQHYCCDControlAvailable(handle, CAM_MECHANICALSHUTTER) == QHYCCD_SUCCESS);

    return true;
}

// ────────────────────────────────────────────────────────────────────────────
// Control parameters
// ────────────────────────────────────────────────────────────────────────────

bool QHYSDKWrapper::is_control_available(const std::string& camera_id, int control_id) {
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    return IsQHYCCDControlAvailable(ref.handle.get(), static_cast<CONTROL_ID>(control_id)) == QHYCCD_SUCCESS;
}

double QHYSDKWrapper::get_param(const std::string& camera_id, int control_id) {
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    return GetQHYCCDParam(ref.handle.get(), static_cast<CONTROL_ID>(control_id));
}

QHYControlRange QHYSDKWrapper::get_param_range(const std::string& camera_id, int control_id) {
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    qhyccd_handle* handle = ref.handle.get();

    QHYControlRange range{};
    uint32_t ret = GetQHYCCDParamMinMaxStep(handle, static_cast<CONTROL_ID>(control_id),
                                            &range.min, &range.max, &range.step);
    range.available = (ret == QHYCCD_SUCCESS);
    return range;
}

void QHYSDKWrapper::set_param(const std::string& camera_id, int control_id, double value) {
    // Some params (e.g. MANULPWM) can block for an extended time on real
    // hardware, same as ControlQHYCCDTemp below. Fetch the handle+call_mutex
    // under pimpl_->mutex (brief), then release it before the call: close_camera()
    // during a concurrent disconnect takes pimpl_->table_mutex and then pimpl_->mutex,
    // and must not stall behind this call, which holds neither. It can still wait
    // for an open, a scan or a model lookup. The per-handle call_mutex
    // (held for the actual SDK call) is what actually serialises this against
    // every other call on the SAME handle -- see the SharedHandle comment.
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    check_result(SetQHYCCDParam(ref.handle.get(), static_cast<CONTROL_ID>(control_id), value), "SetQHYCCDParam");
}

// ────────────────────────────────────────────────────────────────────────────
// Image configuration
// ────────────────────────────────────────────────────────────────────────────

void QHYSDKWrapper::set_resolution(const std::string& camera_id,
                                   uint32_t start_x, uint32_t start_y,
                                   uint32_t width, uint32_t height) {
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    check_result(SetQHYCCDResolution(ref.handle.get(), start_x, start_y, width, height), "SetQHYCCDResolution");
}

void QHYSDKWrapper::set_bin_mode(const std::string& camera_id,
                                 uint32_t wbin, uint32_t hbin) {
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    check_result(SetQHYCCDBinMode(ref.handle.get(), wbin, hbin), "SetQHYCCDBinMode");
}

void QHYSDKWrapper::set_bits_mode(const std::string& camera_id, uint32_t bits) {
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    check_result(SetQHYCCDBitsMode(ref.handle.get(), bits), "SetQHYCCDBitsMode");
}

uint32_t QHYSDKWrapper::get_mem_length(const std::string& camera_id) {
    ALPACA_LOG_DEBUG("QHY", "get_mem_length: acquiring call_mutex...");
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    ALPACA_LOG_DEBUG("QHY", "get_mem_length: call_mutex acquired, calling GetQHYCCDMemLength...");
    uint32_t len = GetQHYCCDMemLength(ref.handle.get());
    ALPACA_LOG_DEBUG("QHY", "get_mem_length: GetQHYCCDMemLength returned " + std::to_string(len));
    return len;
}

// ────────────────────────────────────────────────────────────────────────────
// Exposure
// ────────────────────────────────────────────────────────────────────────────

bool QHYSDKWrapper::start_single_frame(const std::string& camera_id) {
    // Held across ExpQHYCCDSingleFrame like every other call (see the
    // SharedHandle comment): this call arms the exposure, and letting some
    // OTHER call (e.g. a gain read) interleave here has the same wedge risk
    // as interleaving with the download itself.
    ALPACA_LOG_DEBUG("QHY", "start_single_frame: acquiring call_mutex...");
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    ALPACA_LOG_DEBUG("QHY", "start_single_frame: call_mutex acquired, calling ExpQHYCCDSingleFrame...");
    uint32_t ret = ExpQHYCCDSingleFrame(ref.handle.get());
    ALPACA_LOG_DEBUG(
        "QHY", "start_single_frame: ExpQHYCCDSingleFrame returned 0x" + [ret] {
            std::ostringstream o;
            o << std::hex << ret;
            return o.str();
        }());
    if (ret == QHYCCD_READ_DIRECTLY) {
        return true;
    }
    if (ret != QHYCCD_SUCCESS) {
        throw_if_device_lost(ret, "ExpQHYCCDSingleFrame");
        std::ostringstream oss;
        oss << "ExpQHYCCDSingleFrame failed (code=0x" << std::hex << ret << ")";
        throw AlpacaException(oss.str(), AlpacaError::DriverException);
    }
    return false;
}

uint32_t QHYSDKWrapper::get_exposure_remaining(const std::string& camera_id) {
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    return GetQHYCCDExposureRemaining(ref.handle.get());
}

bool QHYSDKWrapper::get_single_frame(const std::string& camera_id, uint8_t* buffer, uint32_t& width, uint32_t& height,
                                     uint32_t& bpp, uint32_t& channels, const StillWanted& still_wanted) {
    // NOTE: This is the long blocking call the per-handle call_mutex exists
    // for (see the SharedHandle comment) -- every other call on this camera
    // now queues behind it instead of racing it and wedging. cancel_exposure()
    // below is the deliberate exception: it must be able to reach
    // CancelQHYCCDExposingAndReadout WHILE this call is blocked, from another
    // thread, to have any chance of waking it up.
    ALPACA_LOG_DEBUG("QHY", "get_single_frame: acquiring call_mutex...");
    auto ref = pimpl_->get_handle_ref(camera_id);
    std::lock_guard<std::mutex> call_lock(*ref.call_mutex);
    // After the wait for the mutex: a stop that arrived during it cancelled nothing, so the read must not start
    // (#3910).
    if (still_wanted && !still_wanted()) {
        return false;
    }
    ALPACA_LOG_DEBUG("QHY", "get_single_frame: call_mutex acquired, calling GetQHYCCDSingleFrame...");
    // #3878: as a HandleCall, but an unplug also cancels the download, or the SDK's teardown would wait it out.
    const auto frame = unplug().gate.enter_frame(ref.usb);
    if (!frame) {
        throw AlpacaException(detail::left_usb_reason(camera_id), AlpacaError::NotConnected);
    }
    uint32_t ret = GetQHYCCDSingleFrame(ref.handle.get(), &width, &height, &bpp, &channels, buffer);
    ALPACA_LOG_DEBUG(
        "QHY", "get_single_frame: GetQHYCCDSingleFrame returned 0x" + [ret] {
            std::ostringstream o;
            o << std::hex << ret;
            return o.str();
        }());
    throw_if_device_lost(ret, "GetQHYCCDSingleFrame");
    return ret == QHYCCD_SUCCESS;
}

void QHYSDKWrapper::set_single_frame_timeout(const std::string& camera_id, uint32_t timeout_ms) {
    auto ref = pimpl_->get_handle_ref(camera_id);
    std::lock_guard<std::mutex> call_lock(*ref.call_mutex);
    const uint32_t ret = SetQHYCCDSingleFrameTimeOut(ref.handle.get(), timeout_ms);
    throw_if_device_lost(ret, "SetQHYCCDSingleFrameTimeOut");
    if (ret != QHYCCD_SUCCESS) {
        ALPACA_LOG_DEBUG("QHY", failure_text(ret, "SetQHYCCDSingleFrameTimeOut"));
    }
}

void QHYSDKWrapper::cancel_exposure(const std::string& camera_id) {
    // Deliberately does NOT take the per-handle call_mutex that every other
    // function in this file now serialises on (see the SharedHandle comment
    // and get_single_frame() above): this is the SDK's own mechanism for
    // interrupting a GetQHYCCDSingleFrame that's already blocked inside that
    // mutex on another thread. Taking the same mutex here would deadlock --
    // this call would wait for the very call it exists to interrupt.
    // CancelQHYCCDExposingAndReadout is documented/observed to return
    // quickly regardless of whether a read is in flight, so this stays safe
    // to call concurrently.
    std::lock_guard<std::mutex> lock(pimpl_->mutex);
    auto it = pimpl_->handles.find(camera_id);
    if (it == pimpl_->handles.end() || !it->second.handle) {
        return;
    }
    if (const auto call = unplug().gate.enter(it->second.usb)) {
        CancelQHYCCDExposingAndReadout(it->second.handle.get());
    }
}

// ────────────────────────────────────────────────────────────────────────────
// Guide port
// ────────────────────────────────────────────────────────────────────────────

bool QHYSDKWrapper::guide(const std::string& camera_id, uint32_t qhy_direction, uint16_t duration_ms,
                          const StillWanted& still_wanted) {
    // Holds the per-handle call_mutex for the full ControlQHYCCDGuide call (up
    // to the pulse duration, e.g. 2s) -- the caller (qhy_camera_driver's
    // pulse_guide()) already runs this in its pulse slot so it never
    // blocks the HTTP thread, but it still serialises against every other SDK
    // call on this handle for that duration (see the SharedHandle comment).
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    // After the wait for the mutex, which a readout can hold for a minute (#3910).
    if (still_wanted && !still_wanted()) {
        return false;
    }
    check_result(ControlQHYCCDGuide(ref.handle.get(), qhy_direction, duration_ms), "ControlQHYCCDGuide");
    return true;
}

// ────────────────────────────────────────────────────────────────────────────
// Temperature control
// ────────────────────────────────────────────────────────────────────────────

void QHYSDKWrapper::control_temp(const std::string& camera_id, double target_temp_c) {
    // NOTE: ControlQHYCCDTemp blocks for ~10s (PID loop) and now goes through
    // the per-handle call_mutex like every other call (see the SharedHandle
    // comment) -- the camera driver's temp-control thread already skips its
    // own call while an exposure is in flight (see qhy_camera_driver.cpp), so
    // this mutex is a backstop for calls this file doesn't otherwise know
    // about, not the primary way exposures avoid stalling behind a PID cycle.
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    // ControlQHYCCDTemp implements PID cooler control — must be called ~every second
    // Only the removal code is read (#3527): a plain failure of one PID step is not, so a cooled camera's bus is not
    // rescanned every second by the driver's loss check.
    throw_if_device_lost(ControlQHYCCDTemp(ref.handle.get(), target_temp_c), "ControlQHYCCDTemp");
}

// ────────────────────────────────────────────────────────────────────────────
// Filter wheel (integrated CFW)
// ────────────────────────────────────────────────────────────────────────────

void QHYSDKWrapper::move_cfw(const std::string& camera_id, int position) {
    // Matches the release-before-call pattern used by set_param()/
    // control_temp()/get_single_frame() above: fetch the shared_ptr under the
    // lock, then call the SDK unlocked so this can't stack behind (or block)
    // get_cfw_position()'s much longer hold below. Keep the shared_ptr itself
    // alive across the call so a concurrent close_camera() can't invalidate
    // the handle mid-call (see the Impl comment).
    // The single-ASCII-digit protocol below only has room for slots 0-9;
    // QHY's current lineup tops out at 9 slots, but the web UI accepts a
    // custom slot count up to 16, so make the protocol's real ceiling
    // explicit rather than silently sending a bogus byte for position 10+ or
    // a negative one (#2899).
    if (position < 0 || position > 9) {
        throw AlpacaException("Filter position out of range for QHY CFW protocol (max 9)", AlpacaError::InvalidValue);
    }

    // The CFW shares this camera's physical handle (see the SharedHandle
    // comment / qhy_sdk_wrapper.h), so a filter move commanded while the
    // camera is mid-exposure now queues behind the per-handle call_mutex
    // instead of racing GetQHYCCDSingleFrame and wedging both.
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    // After the call lock: the order can wait behind a frame download, and the pull can land in that wait (#3878).
    pimpl_->refuse_if_left_usb(camera_id);

    // SDK convention (per the 25.09.29 SDK's ControlCFW.cpp sample): the order is a
    // single ASCII digit '0'-'9' for the target slot, not a raw byte.
    char order = static_cast<char>('0' + position);
    const uint32_t ret = SendOrder2QHYCCDCFW(ref.handle.get(), &order, 1);
    check_result(ret, "SendOrder2QHYCCDCFW");
}

int QHYSDKWrapper::get_cfw_position(const std::string& camera_id) {
    // GetQHYCCDCFWStatus is a genuine ~100-130ms hardware round trip on real
    // miniCam8M hardware (ConformU finding, see qhy_filterwheel_driver.cpp),
    // and the filter wheel driver's get_position() calls this at most every
    // 500 ms while a move is in flight (#3878). Now goes through the per-handle call_mutex
    // like every other call (see the SharedHandle comment): a Position poll
    // arriving while the camera is downloading a frame will wait for that
    // download instead of racing it -- slower than the old always-unlocked
    // call, but correct; the old behavior could wedge both the download and
    // this read together on real hardware.
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    pimpl_->refuse_if_left_usb(camera_id);  // #3878, after the call lock as in move_cfw()

    char status[64] = {};
    const uint32_t ret = GetQHYCCDCFWStatus(ref.handle.get(), status);
    throw_if_device_lost(ret, "GetQHYCCDCFWStatus");
    if (ret != QHYCCD_SUCCESS) {
        return -1;  // any other failure is the moving answer, as before (no failed-read latch)
    }
    // Settled position is reported as an ASCII digit; any other value means
    // the wheel is still moving or the status is not yet known.
    if (status[0] < '0' || status[0] > '9') {
        return -1;
    }
    return status[0] - '0';
}

// ────────────────────────────────────────────────────────────────────────────
// Readout modes
// ────────────────────────────────────────────────────────────────────────────

uint32_t QHYSDKWrapper::get_num_readout_modes(const std::string& camera_id) {
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    uint32_t num = 0;
    if (GetQHYCCDNumberOfReadModes(ref.handle.get(), &num) != QHYCCD_SUCCESS) {
        return 1; // Default: at least one mode
    }
    return num > 0 ? num : 1;
}

std::string QHYSDKWrapper::get_readout_mode_name(const std::string& camera_id,
                                                  uint32_t mode_index) {
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    char name_buf[64] = {};
    if (GetQHYCCDReadModeName(ref.handle.get(), mode_index, name_buf) == QHYCCD_SUCCESS) {
        return std::string(name_buf);
    }
    return "Mode " + std::to_string(mode_index);
}

void QHYSDKWrapper::set_readout_mode(const std::string& camera_id, uint32_t mode_index) {
    auto ref = pimpl_->get_handle_ref(camera_id);
    const Impl::HandleCall call(ref, camera_id);
    check_result(SetQHYCCDReadMode(ref.handle.get(), mode_index), "SetQHYCCDReadMode");
    // Re-run InitQHYCCD on the SAME already-open handle (no Close/Open cycle
    // -- this handle may be shared with the CFW driver via open_count, so
    // tearing it down here isn't an option). QHY's own official
    // VS2022_Basic_Single sample calls SetQHYCCDReadMode BEFORE
    // SetQHYCCDStreamMode/InitQHYCCD; our driver (and every other client
    // examined during this investigation -- INDIGO's ccd_qhy/ccd_qhy2
    // included) only ever calls SetQHYCCDReadMode AFTER the handle's initial
    // Init, since the mode is a client-driven property set well after
    // connect. On real miniCam8M hardware this ordering difference is the
    // ENTIRE root cause of "Linearity HDR" taking ~60-75s to download
    // instead of under a second: re-calling InitQHYCCD right after
    // SetQHYCCDReadMode (still on the original handle, no reopen needed)
    // reproduces the fast path exactly like calling ReadMode-then-Init from
    // a cold handle does. Confirmed via a from-scratch standalone repro,
    // A/B/A across three back-to-back runs.
    check_result(InitQHYCCD(ref.handle.get()), "InitQHYCCD (post-ReadMode)");
}

// ────────────────────────────────────────────────────────────────────────────
// SDK version
// ────────────────────────────────────────────────────────────────────────────

std::string QHYSDKWrapper::get_sdk_version() {
    // Served from the cache filled at ensure_resource time: this getter is
    // reached from configure/management paths (configureddevices SdkVersion,
    // DriverInfo) where touching libqhyccd at all is unsafe pre-init — the
    // library's first entry point spawns its PnP listener thread, which
    // segfaults on hosts without a working USB stack. Empty until the first
    // real camera operation initializes the SDK. Takes only the leaf
    // sdk_version_mutex, so it returns while open_camera() holds
    // `table_mutex` across a USB open (open-astro#1646).
    std::lock_guard<std::mutex> lock(pimpl_->sdk_version_mutex);
    return pimpl_->sdk_version_cache;
}

} // namespace alpacacore::vendor::qhy
