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

// The Altaircam_* C API of fake_toupcam_c_api.h (issue #2903). This is the only file in alpacacore_altair_c_api_tests
// that may define these C symbols; it is never linked into alpacacore_tests, which links libaltaircam.so. Each
// definition repeats altaircam.h's own signature inside extern "C", so a signature drift is a conflicting declaration.

#include <altaircam.h>

#include <cstdlib>
#include <new>

#include "fake_toupcam_c_api.h"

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

const char* Altaircam_Version() { return fake::version(); }
unsigned Altaircam_EnumV2(AltaircamDeviceV2 arr[ALTAIRCAM_MAX]) {
    return fake::enum_v2<AltaircamDeviceV2, AltaircamModelV2>(arr);
}
HAltaircam Altaircam_Open(const char* camId) { return static_cast<HAltaircam>(fake::open(camId)); }
void Altaircam_Close(HAltaircam h) { fake::close(h); }
HRESULT Altaircam_StartPullModeWithCallback(HAltaircam h, PALTAIRCAM_EVENT_CALLBACK funEvent, void* ctxEvent) {
    return fake::start_pull_mode(h, funEvent, ctxEvent);
}
HRESULT Altaircam_Stop(HAltaircam h) { return fake::stop(h); }
HRESULT Altaircam_Trigger(HAltaircam h, unsigned short nNumber) { return fake::trigger(h, nNumber); }
HRESULT Altaircam_PullImageV4(HAltaircam h, void* /*pImageData*/, int bStill, int bits, int rowPitch,
                              AltaircamFrameInfoV4* pInfo) {
    return fake::pull_image_v4(h, bStill, bits, rowPitch, pInfo);
}
HRESULT Altaircam_get_ExpTimeRange(HAltaircam h, unsigned* nMin, unsigned* nMax, unsigned* nDef) {
    return fake::get_exp_time_range(h, nMin, nMax, nDef);
}
HRESULT Altaircam_get_ExpoTime(HAltaircam h, unsigned* Time) { return fake::get_expo_time(h, Time); }
HRESULT Altaircam_put_ExpoTime(HAltaircam h, unsigned Time) { return fake::put_expo_time(h, Time); }
HRESULT Altaircam_put_AutoExpoEnable(HAltaircam h, int mode) { return fake::put_auto_expo_enable(h, mode); }
HRESULT Altaircam_get_ExpoAGainRange(HAltaircam h, unsigned short* nMin, unsigned short* nMax, unsigned short* nDef) {
    return fake::get_expo_again_range(h, nMin, nMax, nDef);
}
HRESULT Altaircam_get_ExpoAGain(HAltaircam h, unsigned short* Gain) { return fake::get_expo_again(h, Gain); }
HRESULT Altaircam_put_ExpoAGain(HAltaircam h, unsigned short Gain) { return fake::put_expo_again(h, Gain); }
HRESULT Altaircam_get_Roi(HAltaircam h, unsigned* pxOffset, unsigned* pyOffset, unsigned* pxWidth, unsigned* pyHeight) {
    return fake::get_roi(h, pxOffset, pyOffset, pxWidth, pyHeight);
}
HRESULT Altaircam_put_Roi(HAltaircam h, unsigned xOffset, unsigned yOffset, unsigned xWidth, unsigned yHeight) {
    return fake::put_roi(h, xOffset, yOffset, xWidth, yHeight);
}
HRESULT Altaircam_get_Option(HAltaircam h, unsigned iOption, int* piValue) {
    return fake::get_option(h, iOption, piValue);
}
HRESULT Altaircam_put_Option(HAltaircam h, unsigned iOption, int iValue) {
    return fake::put_option(h, iOption, iValue);
}
HRESULT Altaircam_get_Size(HAltaircam h, int* pWidth, int* pHeight) { return fake::get_size(h, pWidth, pHeight); }
HRESULT Altaircam_get_FinalSize(HAltaircam h, int* pWidth, int* pHeight) {
    return fake::get_final_size(h, pWidth, pHeight);
}
HRESULT Altaircam_get_RawFormat(HAltaircam h, unsigned* pFourCC, unsigned* pBitsPerPixel) {
    return fake::get_raw_format(h, pFourCC, pBitsPerPixel);
}
HRESULT Altaircam_get_Temperature(HAltaircam h, short* pTemperature) { return fake::get_temperature(h, pTemperature); }
HRESULT Altaircam_get_SerialNumber(HAltaircam h, char sn[32]) { return fake::get_serial_number(h, sn); }
HRESULT Altaircam_get_FwVersion(HAltaircam h, char fwver[16]) { return fake::get_fw_version(h, fwver); }
HRESULT Altaircam_get_HwVersion(HAltaircam h, char hwver[16]) { return fake::get_hw_version(h, hwver); }
HRESULT Altaircam_get_FpgaVersion(HAltaircam h, char fpgaver[16]) { return fake::get_fpga_version(h, fpgaver); }
HRESULT Altaircam_get_ProductionDate(HAltaircam h, char pdate[10]) { return fake::get_production_date(h, pdate); }
HRESULT Altaircam_get_PixelSize(HAltaircam h, unsigned nResolutionIndex, float* x, float* y) {
    return fake::get_pixel_size(h, nResolutionIndex, x, y);
}
HRESULT Altaircam_ST4PlusGuide(HAltaircam h, unsigned nDirect, unsigned nDuration) {
    return fake::st4_plus_guide(h, nDirect, nDuration);
}
HRESULT Altaircam_ST4PlusGuideState(HAltaircam h) { return fake::st4_plus_guide_state(h); }
HRESULT Altaircam_AAF(HAltaircam h, int action, int outVal, int* inVal) { return fake::aaf(h, action, outVal, inVal); }

}  // extern "C"
