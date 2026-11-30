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

// The Toupcam_* C API of fake_toupcam_c_api.h (issue #2903). This is the only file in alpacacore_touptek_c_api_tests
// that may define these C symbols; it is never linked into alpacacore_tests, which links libtoupcam.so. Each
// definition repeats toupcam.h's own signature inside extern "C", so a signature drift is a conflicting declaration.

#include "fake_toupcam_c_api.h"

#include <toupcam.h>

#include <cstdlib>
#include <new>

namespace fake = alpacacore::test::fake_toupcam_c;

// The executable's global allocator: malloc, or one std::bad_alloc when an Open armed it, so a case can fail the
// binding's first allocation after a successful Open (Library::fail_allocation_after_open).
void* operator new(std::size_t size) {
    if (fake::allocation_failure_armed()) {
        fake::allocation_failure_armed() = false;
        throw std::bad_alloc();
    }
    if (void* p =
            std::malloc(size == 0 ? 1 : size)) {  // NOLINT(cppcoreguidelines-no-malloc): the global allocator itself
        return p;
    }
    throw std::bad_alloc();
}
void operator delete(void* p) noexcept {
    std::free(p);
}  // NOLINT(cppcoreguidelines-no-malloc): the global allocator itself
void operator delete(void* p, std::size_t) noexcept {
    std::free(p);
}  // NOLINT(cppcoreguidelines-no-malloc): the global allocator itself

extern "C" {

const char* Toupcam_Version() { return fake::version(); }
unsigned Toupcam_EnumV2(ToupcamDeviceV2 arr[TOUPCAM_MAX]) {
    return fake::enum_v2<ToupcamDeviceV2, ToupcamModelV2>(arr);
}
HToupcam Toupcam_Open(const char* camId) { return static_cast<HToupcam>(fake::open(camId)); }
void Toupcam_Close(HToupcam h) { fake::close(h); }
HRESULT Toupcam_StartPullModeWithCallback(HToupcam h, PTOUPCAM_EVENT_CALLBACK funEvent, void* ctxEvent) {
    return fake::start_pull_mode(h, funEvent, ctxEvent);
}
HRESULT Toupcam_Stop(HToupcam h) { return fake::stop(h); }
HRESULT Toupcam_Trigger(HToupcam h, unsigned short nNumber) { return fake::trigger(h, nNumber); }
HRESULT Toupcam_PullImageV4(HToupcam h, void* /*pImageData*/, int bStill, int bits, int rowPitch,
                            ToupcamFrameInfoV4* pInfo) {
    return fake::pull_image_v4(h, bStill, bits, rowPitch, pInfo);
}
HRESULT Toupcam_get_ExpTimeRange(HToupcam h, unsigned* nMin, unsigned* nMax, unsigned* nDef) {
    return fake::get_exp_time_range(h, nMin, nMax, nDef);
}
HRESULT Toupcam_get_ExpoTime(HToupcam h, unsigned* Time) { return fake::get_expo_time(h, Time); }
HRESULT Toupcam_put_ExpoTime(HToupcam h, unsigned Time) { return fake::put_expo_time(h, Time); }
HRESULT Toupcam_put_AutoExpoEnable(HToupcam h, int mode) { return fake::put_auto_expo_enable(h, mode); }
HRESULT Toupcam_get_ExpoAGainRange(HToupcam h, unsigned short* nMin, unsigned short* nMax, unsigned short* nDef) {
    return fake::get_expo_again_range(h, nMin, nMax, nDef);
}
HRESULT Toupcam_get_ExpoAGain(HToupcam h, unsigned short* Gain) { return fake::get_expo_again(h, Gain); }
HRESULT Toupcam_put_ExpoAGain(HToupcam h, unsigned short Gain) { return fake::put_expo_again(h, Gain); }
HRESULT Toupcam_get_Roi(HToupcam h, unsigned* pxOffset, unsigned* pyOffset, unsigned* pxWidth, unsigned* pyHeight) {
    return fake::get_roi(h, pxOffset, pyOffset, pxWidth, pyHeight);
}
HRESULT Toupcam_put_Roi(HToupcam h, unsigned xOffset, unsigned yOffset, unsigned xWidth, unsigned yHeight) {
    return fake::put_roi(h, xOffset, yOffset, xWidth, yHeight);
}
HRESULT Toupcam_get_Option(HToupcam h, unsigned iOption, int* piValue) { return fake::get_option(h, iOption, piValue); }
HRESULT Toupcam_put_Option(HToupcam h, unsigned iOption, int iValue) { return fake::put_option(h, iOption, iValue); }
HRESULT Toupcam_get_Size(HToupcam h, int* pWidth, int* pHeight) { return fake::get_size(h, pWidth, pHeight); }
HRESULT Toupcam_get_FinalSize(HToupcam h, int* pWidth, int* pHeight) {
    return fake::get_final_size(h, pWidth, pHeight);
}
HRESULT Toupcam_get_RawFormat(HToupcam h, unsigned* pFourCC, unsigned* pBitsPerPixel) {
    return fake::get_raw_format(h, pFourCC, pBitsPerPixel);
}
HRESULT Toupcam_get_Temperature(HToupcam h, short* pTemperature) { return fake::get_temperature(h, pTemperature); }
HRESULT Toupcam_get_SerialNumber(HToupcam h, char sn[32]) { return fake::get_serial_number(h, sn); }
HRESULT Toupcam_get_FwVersion(HToupcam h, char fwver[16]) { return fake::get_fw_version(h, fwver); }
HRESULT Toupcam_get_HwVersion(HToupcam h, char hwver[16]) { return fake::get_hw_version(h, hwver); }
HRESULT Toupcam_get_FpgaVersion(HToupcam h, char fpgaver[16]) { return fake::get_fpga_version(h, fpgaver); }
HRESULT Toupcam_get_ProductionDate(HToupcam h, char pdate[10]) { return fake::get_production_date(h, pdate); }
HRESULT Toupcam_get_PixelSize(HToupcam h, unsigned nResolutionIndex, float* x, float* y) {
    return fake::get_pixel_size(h, nResolutionIndex, x, y);
}
HRESULT Toupcam_ST4PlusGuide(HToupcam h, unsigned nDirect, unsigned nDuration) {
    return fake::st4_plus_guide(h, nDirect, nDuration);
}
HRESULT Toupcam_ST4PlusGuideState(HToupcam h) { return fake::st4_plus_guide_state(h); }
HRESULT Toupcam_AAF(HToupcam h, int action, int outVal, int* inVal) { return fake::aaf(h, action, outVal, inVal); }

}  // extern "C"
