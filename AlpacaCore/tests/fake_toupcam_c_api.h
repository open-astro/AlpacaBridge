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

// A fake of the ToupTek family C API (toupcam.h and its Altair rename, altaircam.h) for the shared SDK binding
// ToupcamFamilySDK (issue #2903, the shape of #2878). The family libraries differ only in their prefix, so this
// header holds one brand-neutral library and the bodies of the 32 calls the binding makes; fake_toupcam_c_api.cpp
// (Toupcam_*) and fake_altaircam_c_api.cpp (Altaircam_*) each define those C functions with their own header's
// signatures, as one-line forwards to the bodies here, and link into alpacacore_touptek_c_api_tests and
// alpacacore_altair_c_api_tests in place of libtoupcam.so and libaltaircam.so. This header includes no SDK header;
// the bodies that fill an SDK struct are templates over the brand's struct type (the layouts are identical). It sits
// below the ToupTekSDK seam: the driver cases keep FakeToupTekSDK (fake_touptek_sdk.h).
//
// The units sit in slot order, plus the values the calls read and write. A handle is the unit's slot, encoded as an
// opaque pointer the binding only stores and passes back. The fake answers the SDK's HRESULTs and takes the harsher
// side where the header leaves room (decision 0015 rule 4): a per-device call on a handle that is not open answers
// E_INVALIDARG (the real library would act on a freed handle), on a pulled unit E_GEN_FAILURE, except an AAF read,
// which answers S_OK and 0 as a pulled AAF did on the rig (issue #3635), and on an option the unit does not have
// E_NOTIMPL (never a plausible 0). Open of an unknown,
// pulled or already open id answers null, since the SDK allows one handle per device. script() makes the next calls
// of one function return the given codes without doing the work. Every entry point appends to the call ledger.
//
// Single-threaded: the cases call the binding from the test thread, so the state takes no lock, and no fake function
// blocks (decision 0015 rule 5). The binding is a process-wide singleton whose open table outlives a case, so a case
// closes every unit it opens; reset() fails when a unit is still open.
//
// KNOWN PARITY GAPS (the real SDK, not modelled here):
// - No timing, no USB and no image data: Trigger only records the frame count, PullImageV4 answers the next queued
//   frame's size (or E_PENDING) and writes no pixels, and the event callback runs only when a case calls it.
//   ST4PlusGuide returns at once and the guide state reads guiding until a case clears it.
// - Options are a plain map: no option has side effects on another (the AFW home, the fan/TEC interlock and
//   OPTION_BINNING's effect on the frame size are not modelled), and no value is range-checked.
// - The pulled-unit code (E_GEN_FAILURE) is a guess: no ToupTek or Altair pull has been recorded.
// - Only the 32 calls in ALPACACORE_TOUPCAM_FAMILY_FUNCTIONS are defined: the binding makes no other.

#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <initializer_list>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace alpacacore::test::fake_toupcam_c {

// The HRESULTs the family headers define only under <BRAND>_HRESULT_ERRORCODE_NEEDED.
constexpr int kS_OK = 0;
constexpr int kS_FALSE = 1;
constexpr int kE_UNEXPECTED = static_cast<int>(0x8000ffffu);
constexpr int kE_NOTIMPL = static_cast<int>(0x80004001u);
constexpr int kE_INVALIDARG = static_cast<int>(0x80070057u);
constexpr int kE_GEN_FAILURE = static_cast<int>(0x8007001fu);
constexpr int kE_PENDING = static_cast<int>(0x8000000au);

/// A scripted entry that answers normally: script(fn, {kPass, CODE}) fails the second call only.
constexpr int kPass = 0x7fffffff;

/// One call the binding made: the C function, the slot its handle names (-1 for none or an unknown handle) and up to
/// two of its arguments (the option and value of put_Option, the bits and row pitch of PullImageV4, ...).
struct Call {
    std::string fn;
    int slot;
    long long a;
    long long b;
};

struct Frame {
    unsigned width;
    unsigned height;
};

struct Unit {
    std::string displayname;  // written into DeviceV2::displayname[64], unterminated when it fills it
    std::string id;           // written into DeviceV2::id[64], the same way
    bool has_model = true;    // false: EnumV2 lists the unit with a null model block
    std::optional<std::string> model_name = "G3M715C";  // nullopt: a model block whose name is null
    unsigned long long flag = 0;
    unsigned maxfanspeed = 0;
    unsigned preview = 1;  // resolutions; res[0] is width x height
    float xpixsz = 2.9F;
    float ypixsz = 2.9F;
    unsigned width = 3008;
    unsigned height = 3008;
    bool listed = true;  // false: pulled, no longer enumerated; per-device calls answer E_GEN_FAILURE (AAF reads 0)
    bool open = false;
    std::map<unsigned, int> options;  // get_Option / put_Option; an option not here answers E_NOTIMPL
    unsigned expo_min = 100;
    unsigned expo_max = 3600000000U;
    unsigned expo_def = 10000;
    unsigned expo_us = 10000;
    int auto_expo = -1;  // the last put_AutoExpoEnable mode
    unsigned short gain_min = 100;
    unsigned short gain_max = 5000;
    unsigned short gain_def = 100;
    unsigned short gain = 100;
    unsigned roi_x = 0;
    unsigned roi_y = 0;
    unsigned roi_w = 0;
    unsigned roi_h = 0;
    int size_w = 3008;
    int size_h = 3008;
    int final_w = 3008;
    int final_h = 3008;
    unsigned four_cc = 0x59595959U;  // 'YYYY'
    unsigned raw_bits = 12;
    std::optional<short> temperature;     // deci-degrees C; nullopt answers E_NOTIMPL
    std::string serial = "TP0123456789";  // written into sn[32], unterminated when it fills it
    // Written into fwver[16], hwver[16], fpgaver[16] and pdate[10]; nullopt refuses with E_NOTIMPL after writing
    // "refused" into the buffer (a refusal is not promised to leave the buffer alone).
    std::optional<std::string> fw_version = "4.1.2.20221031";
    std::optional<std::string> hw_version = "4.0";
    std::optional<std::string> fpga_version = "4.34";
    std::optional<std::string> production_date = "20260310";
    void (*callback)(unsigned, void*) = nullptr;
    void* callback_ctx = nullptr;
    bool streaming = false;
    std::vector<unsigned> triggers;
    std::deque<Frame> frames;                           // what PullImageV4 hands out, one per call, while streaming
    std::vector<std::pair<unsigned, unsigned>> pulses;  // direction, duration ms
    bool guiding = false;                               // ST4PlusGuideState: S_OK while true, else S_FALSE
    std::map<std::pair<int, int>, int> aaf_reads;       // AAF(action, outVal, &in): (action, outVal) -> in
    std::vector<std::pair<int, int>> aaf_writes;        // AAF(action, outVal, nullptr): action, outVal
};

struct Library {
    std::deque<Unit> units;  // a deque, so a reference to a unit survives adding another
    std::vector<Call> calls;
    std::map<std::string, std::deque<int>> scripted;
    const char* sdk_version = "60.31488.20260519";  // nullptr: the SDK returns no version string
    bool fail_allocation_after_open = false;        // the next successful Open arms a one-shot operator new failure
    int stray_closes = 0;                           // Close of a handle that is not open (a use of a freed handle)

    /// The next calls of @p fn return these codes, one each, without doing the work (for Open, any code but kPass
    /// answers null).
    void script(const std::string& fn, std::initializer_list<int> codes) {
        auto& queue = scripted[fn];
        queue.insert(queue.end(), codes);
    }
    [[nodiscard]] std::size_t count(const std::string& fn) const {
        std::size_t n = 0;
        for (const auto& call : calls) n += call.fn == fn ? 1 : 0;
        return n;
    }
    /// The last call of @p fn; throws when there is none.
    [[nodiscard]] const Call& last(const std::string& fn) const {
        for (auto it = calls.rbegin(); it != calls.rend(); ++it) {
            if (it->fn == fn) return *it;
        }
        throw std::logic_error("fake_toupcam_c: no call of " + fn);
    }
};

inline Library& lib() {
    static Library state;
    return state;
}

/// The one-shot allocation failure the fake's operator new honours (fake_toupcam_c_api.cpp, fake_altaircam_c_api.cpp).
inline bool& allocation_failure_armed() {
    static bool armed = false;
    return armed;
}

/// Clears the library; throws std::logic_error when a unit is still open (a case leaked an open).
inline void reset() {
    for (const auto& unit : lib().units) {
        if (unit.open) {
            throw std::logic_error("fake_toupcam_c::reset(): unit " + unit.id +
                                   " is still open (a case did not close it)");
        }
    }
    lib() = Library{};
    allocation_failure_armed() = false;
}

/// The opaque handle the fake hands out for a slot.
inline void* handle(int slot) {
    return reinterpret_cast<void*>(static_cast<std::uintptr_t>(slot + 1)
                                   << 8U);  // NOLINT(performance-no-int-to-ptr): an opaque handle, never dereferenced
}

inline int slot_of(const void* h) {
    const auto value = reinterpret_cast<std::uintptr_t>(h);
    const auto slot = static_cast<long long>(value >> 8U) - 1;
    if ((value & 0xffU) != 0 || slot < 0 || slot >= static_cast<long long>(lib().units.size())) {
        return -1;
    }
    return static_cast<int>(slot);
}

/// Copies @p text into a fixed SDK char array of @p n bytes, NUL-terminated when it fits and unterminated when it
/// fills the array.
inline void put_text(char* field, std::size_t n, const std::string& text) {
    std::memset(field, 0, n);
    std::memcpy(field, text.data(), text.size() < n ? text.size() : n);
}

namespace detail {

inline std::optional<int> take_script(const std::string& fn) {
    auto it = lib().scripted.find(fn);
    if (it == lib().scripted.end() || it->second.empty()) {
        return std::nullopt;
    }
    const int code = it->second.front();
    it->second.pop_front();
    if (code == kPass) {
        return std::nullopt;
    }
    return code;
}

/// Records a per-device call and answers the code it returns before doing its work: a scripted code, then the
/// handle's own state. On S_OK, @p unit is the open unit.
inline int enter(const char* fn, const void* h, Unit*& unit, long long a = 0, long long b = 0) {
    const int slot = slot_of(h);
    lib().calls.push_back({fn, slot, a, b});
    if (auto code = take_script(fn)) {
        return *code;
    }
    if (slot < 0 || !lib().units[static_cast<std::size_t>(slot)].open) {
        return kE_INVALIDARG;
    }
    unit = &lib().units[static_cast<std::size_t>(slot)];
    if (!unit->listed) {
        return kE_GEN_FAILURE;
    }
    return kS_OK;
}

/// A version text into its fixed buffer, or the refusal.
inline int version_text(const char* fn, const void* h, char* out, std::size_t n,
                        std::optional<std::string> Unit::*field) {
    Unit* unit = nullptr;
    if (const int hr = enter(fn, h, unit); hr != kS_OK) {
        return hr;
    }
    const auto& text = unit->*field;
    put_text(out, n, text ? *text : std::string("refused"));
    return text ? kS_OK : kE_NOTIMPL;
}

}  // namespace detail

// --- the call bodies, in ALPACACORE_TOUPCAM_FAMILY_FUNCTIONS order --------------------------------------------------

inline const char* version() {
    lib().calls.push_back({"Version", -1, 0, 0});
    return lib().sdk_version;
}

/// EnumV2: the listed units in slot order. The model blocks stay valid for the whole process, as the SDK's are
/// ("functionally equivalent to a global constant").
template <class DeviceV2, class ModelV2>
unsigned enum_v2(DeviceV2* arr) {
    static std::deque<ModelV2> models;
    static std::deque<std::string> names;
    lib().calls.push_back({"EnumV2", -1, 0, 0});
    unsigned n = 0;
    for (const auto& unit : lib().units) {
        if (!unit.listed) {
            continue;
        }
        if (arr != nullptr) {
            DeviceV2& device = arr[n];
            device = DeviceV2{};
            put_text(device.displayname, sizeof(device.displayname), unit.displayname);
            put_text(device.id, sizeof(device.id), unit.id);
            if (unit.has_model) {
                ModelV2& model = models.emplace_back();
                if (unit.model_name) {
                    model.name = names.emplace_back(*unit.model_name).c_str();
                }
                model.flag = unit.flag;
                model.preview = unit.preview;
                model.maxfanspeed = unit.maxfanspeed;
                model.xpixsz = unit.xpixsz;
                model.ypixsz = unit.ypixsz;
                model.res[0].width = unit.width;
                model.res[0].height = unit.height;
                device.model = &model;
            }
        }
        ++n;
    }
    return n;
}

inline void* open(const char* cam_id) {
    int slot = -1;
    for (std::size_t i = 0; i < lib().units.size(); ++i) {
        const Unit& unit = lib().units[i];
        if (unit.listed && (cam_id == nullptr || unit.id == cam_id)) {
            slot = static_cast<int>(i);
            break;
        }
    }
    lib().calls.push_back({"Open", slot, 0, 0});
    if (detail::take_script("Open") || slot < 0 || lib().units[static_cast<std::size_t>(slot)].open) {
        return nullptr;
    }
    lib().units[static_cast<std::size_t>(slot)].open = true;
    if (lib().fail_allocation_after_open) {
        lib().fail_allocation_after_open = false;
        allocation_failure_armed() = true;  // last: the fake's own ledger push above must not take it
    }
    return handle(slot);
}

inline void close(const void* h) {
    const int slot = slot_of(h);
    lib().calls.push_back({"Close", slot, 0, 0});
    if (slot < 0 || !lib().units[static_cast<std::size_t>(slot)].open) {
        ++lib().stray_closes;
        return;
    }
    Unit& unit = lib().units[static_cast<std::size_t>(slot)];
    unit.open = false;
    unit.streaming = false;
    unit.callback = nullptr;
    unit.callback_ctx = nullptr;
}

inline int start_pull_mode(const void* h, void (*callback)(unsigned, void*), void* ctx) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("StartPullModeWithCallback", h, unit); hr != kS_OK) return hr;
    if (unit->streaming) return kE_UNEXPECTED;
    unit->streaming = true;
    unit->callback = callback;
    unit->callback_ctx = ctx;
    return kS_OK;
}

inline int stop(const void* h) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("Stop", h, unit); hr != kS_OK) return hr;
    unit->streaming = false;
    unit->callback = nullptr;
    unit->callback_ctx = nullptr;
    return kS_OK;
}

inline int trigger(const void* h, unsigned short n) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("Trigger", h, unit, n); hr != kS_OK) return hr;
    if (!unit->streaming) return kE_UNEXPECTED;
    unit->triggers.push_back(n);
    return kS_OK;
}

template <class FrameInfoV4>
int pull_image_v4(const void* h, int still, int bits, int row_pitch, FrameInfoV4* info) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("PullImageV4", h, unit, bits, row_pitch); hr != kS_OK) return hr;
    if (!unit->streaming || still != 0) return kE_UNEXPECTED;
    if (unit->frames.empty()) return kE_PENDING;
    const Frame frame = unit->frames.front();
    unit->frames.pop_front();
    *info = FrameInfoV4{};
    info->v3.width = frame.width;
    info->v3.height = frame.height;
    return kS_OK;
}

inline int get_exp_time_range(const void* h, unsigned* min, unsigned* max, unsigned* def) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("get_ExpTimeRange", h, unit); hr != kS_OK) return hr;
    *min = unit->expo_min;
    *max = unit->expo_max;
    *def = unit->expo_def;
    return kS_OK;
}

inline int get_expo_time(const void* h, unsigned* time) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("get_ExpoTime", h, unit); hr != kS_OK) return hr;
    *time = unit->expo_us;
    return kS_OK;
}

inline int put_expo_time(const void* h, unsigned time) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("put_ExpoTime", h, unit, time); hr != kS_OK) return hr;
    if (time < unit->expo_min || time > unit->expo_max) return kE_INVALIDARG;
    unit->expo_us = time;
    return kS_OK;
}

inline int put_auto_expo_enable(const void* h, int mode) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("put_AutoExpoEnable", h, unit, mode); hr != kS_OK) return hr;
    unit->auto_expo = mode;
    return kS_OK;
}

inline int get_expo_again_range(const void* h, unsigned short* min, unsigned short* max, unsigned short* def) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("get_ExpoAGainRange", h, unit); hr != kS_OK) return hr;
    *min = unit->gain_min;
    *max = unit->gain_max;
    *def = unit->gain_def;
    return kS_OK;
}

inline int get_expo_again(const void* h, unsigned short* gain) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("get_ExpoAGain", h, unit); hr != kS_OK) return hr;
    *gain = unit->gain;
    return kS_OK;
}

inline int put_expo_again(const void* h, unsigned short gain) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("put_ExpoAGain", h, unit, gain); hr != kS_OK) return hr;
    if (gain < unit->gain_min || gain > unit->gain_max) return kE_INVALIDARG;
    unit->gain = gain;
    return kS_OK;
}

inline int get_roi(const void* h, unsigned* x, unsigned* y, unsigned* w, unsigned* height) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("get_Roi", h, unit); hr != kS_OK) return hr;
    *x = unit->roi_x;
    *y = unit->roi_y;
    *w = unit->roi_w;
    *height = unit->roi_h;
    return kS_OK;
}

/// The SDK needs an even offset and span (toupcam.h, Toupcam_put_Roi); an odd one is E_INVALIDARG.
inline int put_roi(const void* h, unsigned x, unsigned y, unsigned w, unsigned height) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("put_Roi", h, unit, x, y); hr != kS_OK) return hr;
    if (((x | y | w | height) & 1U) != 0) return kE_INVALIDARG;
    unit->roi_x = x;
    unit->roi_y = y;
    unit->roi_w = w;
    unit->roi_h = height;
    return kS_OK;
}

inline int get_option(const void* h, unsigned option, int* value) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("get_Option", h, unit, option); hr != kS_OK) return hr;
    auto it = unit->options.find(option);
    if (it == unit->options.end()) return kE_NOTIMPL;
    *value = it->second;
    return kS_OK;
}

inline int put_option(const void* h, unsigned option, int value) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("put_Option", h, unit, option, value); hr != kS_OK) return hr;
    auto it = unit->options.find(option);
    if (it == unit->options.end()) return kE_NOTIMPL;
    it->second = value;
    return kS_OK;
}

inline int get_size(const void* h, int* w, int* height) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("get_Size", h, unit); hr != kS_OK) return hr;
    *w = unit->size_w;
    *height = unit->size_h;
    return kS_OK;
}

inline int get_final_size(const void* h, int* w, int* height) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("get_FinalSize", h, unit); hr != kS_OK) return hr;
    *w = unit->final_w;
    *height = unit->final_h;
    return kS_OK;
}

inline int get_raw_format(const void* h, unsigned* four_cc, unsigned* bits) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("get_RawFormat", h, unit); hr != kS_OK) return hr;
    *four_cc = unit->four_cc;
    *bits = unit->raw_bits;
    return kS_OK;
}

inline int get_temperature(const void* h, short* temperature) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("get_Temperature", h, unit); hr != kS_OK) return hr;
    if (!unit->temperature) return kE_NOTIMPL;
    *temperature = *unit->temperature;
    return kS_OK;
}

inline int get_serial_number(const void* h, char* sn) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("get_SerialNumber", h, unit); hr != kS_OK) return hr;
    put_text(sn, 32, unit->serial);
    return kS_OK;
}

inline int get_fw_version(const void* h, char* out) {
    return detail::version_text("get_FwVersion", h, out, 16, &Unit::fw_version);
}
inline int get_hw_version(const void* h, char* out) {
    return detail::version_text("get_HwVersion", h, out, 16, &Unit::hw_version);
}
inline int get_fpga_version(const void* h, char* out) {
    return detail::version_text("get_FpgaVersion", h, out, 16, &Unit::fpga_version);
}
inline int get_production_date(const void* h, char* out) {
    return detail::version_text("get_ProductionDate", h, out, 10, &Unit::production_date);
}

inline int get_pixel_size(const void* h, unsigned resolution, float* x, float* y) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("get_PixelSize", h, unit, resolution); hr != kS_OK) return hr;
    if (resolution >= unit->preview) {
        *x = -1.0F;  // a refusal is not promised to leave the outputs alone
        *y = -1.0F;
        return kE_INVALIDARG;
    }
    *x = unit->xpixsz;
    *y = unit->ypixsz;
    return kS_OK;
}

inline int st4_plus_guide(const void* h, unsigned direction, unsigned duration_ms) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("ST4PlusGuide", h, unit, direction, duration_ms); hr != kS_OK) return hr;
    if (direction > 3) return kE_INVALIDARG;
    unit->pulses.emplace_back(direction, duration_ms);
    unit->guiding = true;
    return kS_OK;
}

inline int st4_plus_guide_state(const void* h) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("ST4PlusGuideState", h, unit); hr != kS_OK) return hr;
    return unit->guiding ? kS_OK : kS_FALSE;
}

inline int aaf(const void* h, int action, int out_val, int* in_val) {
    Unit* unit = nullptr;
    if (const int hr = detail::enter("AAF", h, unit, action, out_val); hr != kS_OK) {
        // Issue #3635, the rig probe of 2026-12-13: with the cable out the SDK answers every AAF read from the open
        // handle with S_OK and 0 (ISMOVING, GETPOSITION, GETTEMP); a write fails.
        if (hr == kE_GEN_FAILURE && unit != nullptr && in_val != nullptr) {
            *in_val = 0;
            return kS_OK;
        }
        return hr;
    }
    if (in_val == nullptr) {
        unit->aaf_writes.emplace_back(action, out_val);
        return kS_OK;
    }
    auto it = unit->aaf_reads.find({action, out_val});
    if (it == unit->aaf_reads.end()) return kE_NOTIMPL;
    *in_val = it->second;
    return kS_OK;
}

}  // namespace alpacacore::test::fake_toupcam_c
