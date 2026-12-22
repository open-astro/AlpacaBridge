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

// The fake ZWO C API of fake_zwo_c_api.h (issue #2878). This is the only file in alpacacore_zwo_c_api_tests that
// may define these C symbols; it is never linked into alpacacore_tests, which links the vendor libraries.

#include "fake_zwo_c_api.h"

#include <algorithm>
#include <optional>
#include <stdexcept>
#include <utility>

namespace alpacacore::test::fake_zwo_c {

AsiState& asi() {
    static AsiState state;
    return state;
}
EafState& eaf() {
    static EafState state;
    return state;
}
EfwState& efw() {
    static EfwState state;
    return state;
}
CaaState& caa() {
    static CaaState state;
    return state;
}

namespace {

template <class Units>
bool any_open(const Units& units) {
    return std::any_of(units.begin(), units.end(), [](const auto& unit) { return unit.open; });
}

// Records the call and pops the next scripted code for it, if any.
std::optional<int> enter(Library& library, const char* fn, int id) {
    library.calls.push_back({fn, id});
    const auto it = library.scripted.find(fn);
    if (it == library.scripted.end() || it->second.empty()) {
        return std::nullopt;
    }
    const int code = it->second.front();
    it->second.pop_front();
    if (code == kPass) return std::nullopt;
    return code;
}

// The listed units in slot order: what *GetNum counts and the by-index calls walk.
template <class Unit>
std::vector<Unit*> listed_units(std::vector<Unit>& units) {
    std::vector<Unit*> out;
    for (auto& unit : units) {
        if (unit.listed) out.push_back(&unit);
    }
    return out;
}

AsiCamera* find_camera(int id) {
    for (auto& camera : asi().cameras) {
        if (camera.info.CameraID == id) return &camera;
    }
    return nullptr;
}

// A per-device ASI call: unknown id, pulled, or not open and initialised refuse it.
ASI_ERROR_CODE camera_for_call(int id, AsiCamera*& camera) {
    camera = find_camera(id);
    if (camera == nullptr) return ASI_ERROR_INVALID_ID;
    if (!camera->listed) return ASI_ERROR_GENERAL_ERROR;
    if (!camera->open || !camera->initialised) return ASI_ERROR_CAMERA_CLOSED;
    return ASI_SUCCESS;
}

const ASI_CONTROL_CAPS* find_control(const AsiCamera& camera, int type) {
    for (const auto& caps : camera.controls) {
        int raw = 0;
        std::memcpy(&raw, &caps.ControlType, sizeof(int));
        if (raw == type) return &caps;
    }
    return nullptr;
}

template <class Unit>
Unit* find_unit(std::vector<Unit>& units, int id) {
    for (auto& unit : units) {
        if (unit.info.ID == id) return &unit;
    }
    return nullptr;
}

// The accessory codes share their values (SUCCESS 0, INVALID_INDEX 1, INVALID_ID 2, INVALID_VALUE 3, REMOVED 4,
// MOVING 5, GENERAL_ERROR 7, NOT_SUPPORTED 8); CLOSED differs (EAF and CAA 9, EFW 10), so it is passed in.
constexpr int kInvalidIndex = 1;
constexpr int kInvalidId = 2;
constexpr int kInvalidValue = 3;
constexpr int kRemoved = 4;
constexpr int kMoving = 5;
constexpr int kGeneralError = 7;
constexpr int kNotSupported = 8;
static_assert(EAF_ERROR_INVALID_INDEX == kInvalidIndex && EFW_ERROR_INVALID_INDEX == kInvalidIndex &&
              CAA_ERROR_INVALID_INDEX == kInvalidIndex);
static_assert(EAF_ERROR_INVALID_ID == kInvalidId && EFW_ERROR_INVALID_ID == kInvalidId &&
              CAA_ERROR_INVALID_ID == kInvalidId);
static_assert(EAF_ERROR_INVALID_VALUE == kInvalidValue && EFW_ERROR_INVALID_VALUE == kInvalidValue &&
              CAA_ERROR_INVALID_VALUE == kInvalidValue);
static_assert(EAF_ERROR_REMOVED == kRemoved && EFW_ERROR_REMOVED == kRemoved && CAA_ERROR_REMOVED == kRemoved);
static_assert(EAF_ERROR_MOVING == kMoving && EFW_ERROR_MOVING == kMoving && CAA_ERROR_MOVING == kMoving);
static_assert(EAF_ERROR_GENERAL_ERROR == kGeneralError && EFW_ERROR_GENERAL_ERROR == kGeneralError &&
              CAA_ERROR_GENERAL_ERROR == kGeneralError);
static_assert(EAF_ERROR_NOT_SUPPORTED == kNotSupported && EFW_ERROR_NOT_SUPPORTED == kNotSupported &&
              CAA_ERROR_NOT_SUPPORTED == kNotSupported);

// A per-device accessory call: unknown id, pulled, or not open refuse it.
template <class Unit>
int unit_for_call(std::vector<Unit>& units, int id, int closed_code, Unit*& unit) {
    unit = find_unit(units, id);
    if (unit == nullptr) return kInvalidId;
    if (!unit->listed) return kRemoved;
    if (!unit->open) return closed_code;
    return 0;
}

template <class State>
int accessory_num(State& state, const char* fn) {
    if (const auto code = enter(state, fn, -1)) return *code;
    return static_cast<int>(listed_units(state.units).size());
}

template <class State>
int accessory_get_id(State& state, const char* fn, int index, int* id) {
    if (const auto code = enter(state, fn, index)) return *code;
    const auto listed = listed_units(state.units);
    if (index < 0 || index >= static_cast<int>(listed.size())) return kInvalidIndex;
    *id = listed[static_cast<std::size_t>(index)]->info.ID;
    return 0;
}

template <class State>
int accessory_open(State& state, const char* fn, int id) {
    if (const auto code = enter(state, fn, id)) return *code;
    auto* unit = find_unit(state.units, id);
    if (unit == nullptr) return kInvalidId;
    if (!unit->listed) return kRemoved;
    unit->open = true;
    return 0;
}

template <class State>
int accessory_close(State& state, const char* fn, int id) {
    if (const auto code = enter(state, fn, id)) return *code;
    auto* unit = find_unit(state.units, id);
    if (unit == nullptr) return kInvalidId;
    unit->open = false;
    unit->moving = false;
    return 0;
}

// Runs @p body on an open unit, or answers the scripted code or the refusal.
template <class State, class Body>
int accessory_call(State& state, const char* fn, int id, int closed_code, Body&& body) {
    if (const auto code = enter(state, fn, id)) return *code;
    typename decltype(state.units)::value_type* unit = nullptr;
    if (const int code = unit_for_call(state.units, id, closed_code, unit); code != 0) return code;
    return body(*unit);
}

template <class Unit, class Sn>
int write_serial(const Unit& unit, Sn* sn) {
    if (!unit.has_serial) return kNotSupported;
    *sn = unit.serial;
    return 0;
}

template <class Unit>
int write_firmware(const Unit& unit, unsigned char* major, unsigned char* minor, unsigned char* build) {
    *major = unit.firmware[0];
    *minor = unit.firmware[1];
    *build = unit.firmware[2];
    return 0;
}

}  // namespace

void reset() {
    if (any_open(asi().cameras) || any_open(eaf().units) || any_open(efw().units) || any_open(caa().units)) {
        throw std::logic_error("fake_zwo_c::reset(): a unit is still open (a case did not close its link)");
    }
    asi() = AsiState{};
    eaf() = EafState{};
    efw() = EfwState{};
    caa() = CaaState{};
}

}  // namespace alpacacore::test::fake_zwo_c

using namespace alpacacore::test::fake_zwo_c;  // NOLINT(google-build-using-namespace): the C entry points below

// ---- ASICamera2.h ----------------------------------------------------------------------------------------------

int ASIGetNumOfConnectedCameras() {
    if (const auto code = enter(asi(), "ASIGetNumOfConnectedCameras", -1)) return *code;
    return static_cast<int>(listed_units(asi().cameras).size());
}

ASI_ERROR_CODE ASIGetCameraProperty(ASI_CAMERA_INFO* pASICameraInfo, int iCameraIndex) {
    if (const auto code = enter(asi(), "ASIGetCameraProperty", iCameraIndex)) return static_cast<ASI_ERROR_CODE>(*code);
    const auto listed = listed_units(asi().cameras);
    if (iCameraIndex < 0 || iCameraIndex >= static_cast<int>(listed.size())) return ASI_ERROR_INVALID_INDEX;
    *pASICameraInfo = listed[static_cast<std::size_t>(iCameraIndex)]->info;
    return ASI_SUCCESS;
}

ASI_ERROR_CODE ASIOpenCamera(int iCameraID) {
    if (const auto code = enter(asi(), "ASIOpenCamera", iCameraID)) return static_cast<ASI_ERROR_CODE>(*code);
    auto* camera = find_camera(iCameraID);
    if (camera == nullptr) return ASI_ERROR_INVALID_ID;
    if (!camera->listed) return ASI_ERROR_CAMERA_REMOVED;
    camera->open = true;
    camera->initialised = false;
    return ASI_SUCCESS;
}

ASI_ERROR_CODE ASIInitCamera(int iCameraID) {
    if (const auto code = enter(asi(), "ASIInitCamera", iCameraID)) return static_cast<ASI_ERROR_CODE>(*code);
    auto* camera = find_camera(iCameraID);
    if (camera == nullptr) return ASI_ERROR_INVALID_ID;
    if (!camera->open) return ASI_ERROR_CAMERA_CLOSED;
    camera->initialised = true;
    return ASI_SUCCESS;
}

ASI_ERROR_CODE ASICloseCamera(int iCameraID) {
    if (const auto code = enter(asi(), "ASICloseCamera", iCameraID)) return static_cast<ASI_ERROR_CODE>(*code);
    auto* camera = find_camera(iCameraID);
    if (camera == nullptr) return ASI_ERROR_INVALID_ID;
    camera->open = false;
    camera->initialised = false;
    return ASI_SUCCESS;
}

namespace {

// Runs @p body on an open, initialised camera, or answers the scripted code or the refusal.
template <class Body>
ASI_ERROR_CODE camera_call(const char* fn, int id, Body&& body) {
    if (const auto code = enter(asi(), fn, id)) return static_cast<ASI_ERROR_CODE>(*code);
    AsiCamera* camera = nullptr;
    if (const ASI_ERROR_CODE code = camera_for_call(id, camera); code != ASI_SUCCESS) return code;
    return body(*camera);
}

bool supports_format(const ASI_CAMERA_INFO& info, int type) {
    for (const auto format : info.SupportedVideoFormat) {
        int raw = 0;
        std::memcpy(&raw, &format, sizeof(int));
        if (raw == ASI_IMG_END) return false;
        if (raw == type) return true;
    }
    return false;
}

bool supports_bin(const ASI_CAMERA_INFO& info, int bin) {
    for (const int supported : info.SupportedBins) {
        if (supported <= 0) return false;
        if (supported == bin) return true;
    }
    return false;
}

}  // namespace

ASI_ERROR_CODE ASIGetNumOfControls(int iCameraID, int* piNumberOfControls) {
    return camera_call("ASIGetNumOfControls", iCameraID, [&](AsiCamera& camera) {
        *piNumberOfControls = static_cast<int>(camera.controls.size());
        return ASI_SUCCESS;
    });
}

ASI_ERROR_CODE ASIGetControlCaps(int iCameraID, int iControlIndex, ASI_CONTROL_CAPS* pControlCaps) {
    return camera_call("ASIGetControlCaps", iCameraID, [&](AsiCamera& camera) {
        if (iControlIndex < 0 || iControlIndex >= static_cast<int>(camera.controls.size())) {
            return ASI_ERROR_INVALID_CONTROL_TYPE;
        }
        *pControlCaps = camera.controls[static_cast<std::size_t>(iControlIndex)];
        return ASI_SUCCESS;
    });
}

ASI_ERROR_CODE ASIGetControlValue(int iCameraID, ASI_CONTROL_TYPE ControlType, long* plValue, ASI_BOOL* pbAuto) {
    return camera_call("ASIGetControlValue", iCameraID, [&](AsiCamera& camera) {
        const auto* caps = find_control(camera, ControlType);
        if (caps == nullptr) return ASI_ERROR_INVALID_CONTROL_TYPE;
        const auto value = camera.values.find(ControlType);
        *plValue = value == camera.values.end() ? caps->DefaultValue : value->second;
        *pbAuto = camera.autos[ControlType] ? ASI_TRUE : ASI_FALSE;
        return ASI_SUCCESS;
    });
}

ASI_ERROR_CODE ASISetControlValue(int iCameraID, ASI_CONTROL_TYPE ControlType, long lValue, ASI_BOOL bAuto) {
    return camera_call("ASISetControlValue", iCameraID, [&](AsiCamera& camera) {
        const auto* caps = find_control(camera, ControlType);
        if (caps == nullptr) return ASI_ERROR_INVALID_CONTROL_TYPE;
        // The header: "general error, eg: value is out of valid range". A read-only control refuses a write too.
        if (caps->IsWritable != ASI_TRUE || lValue < caps->MinValue || lValue > caps->MaxValue) {
            return ASI_ERROR_GENERAL_ERROR;
        }
        camera.values[ControlType] = lValue;
        camera.autos[ControlType] = bAuto == ASI_TRUE;
        return ASI_SUCCESS;
    });
}

ASI_ERROR_CODE ASISetROIFormat(int iCameraID, int iWidth, int iHeight, int iBin, ASI_IMG_TYPE Img_type) {
    return camera_call("ASISetROIFormat", iCameraID, [&](AsiCamera& camera) {
        if (!supports_bin(camera.info, iBin) || iWidth <= 0 || iHeight <= 0 || iWidth % 8 != 0 || iHeight % 2 != 0 ||
            static_cast<long>(iWidth) * iBin > camera.info.MaxWidth ||
            static_cast<long>(iHeight) * iBin > camera.info.MaxHeight) {
            return ASI_ERROR_INVALID_SIZE;
        }
        if (!supports_format(camera.info, Img_type)) return ASI_ERROR_INVALID_IMGTYPE;
        camera.width = iWidth;
        camera.height = iHeight;
        camera.bin = iBin;
        camera.image_type = Img_type;
        return ASI_SUCCESS;
    });
}

ASI_ERROR_CODE ASIGetROIFormat(int iCameraID, int* piWidth, int* piHeight, int* piBin, ASI_IMG_TYPE* pImg_type) {
    return camera_call("ASIGetROIFormat", iCameraID, [&](AsiCamera& camera) {
        *piWidth = camera.width;
        *piHeight = camera.height;
        *piBin = camera.bin;
        put_raw(*pImg_type, camera.image_type);
        return ASI_SUCCESS;
    });
}

ASI_ERROR_CODE ASISetStartPos(int iCameraID, int iStartX, int iStartY) {
    return camera_call("ASISetStartPos", iCameraID, [&](AsiCamera& camera) {
        // Start positions are in binned pixels, as the ROI is.
        if (iStartX < 0 || iStartY < 0 ||
            static_cast<long>(iStartX + camera.width) * camera.bin > camera.info.MaxWidth ||
            static_cast<long>(iStartY + camera.height) * camera.bin > camera.info.MaxHeight) {
            return ASI_ERROR_OUTOF_BOUNDARY;
        }
        camera.start_x = iStartX;
        camera.start_y = iStartY;
        return ASI_SUCCESS;
    });
}

ASI_ERROR_CODE ASIGetStartPos(int iCameraID, int* piStartX, int* piStartY) {
    return camera_call("ASIGetStartPos", iCameraID, [&](AsiCamera& camera) {
        *piStartX = camera.start_x;
        *piStartY = camera.start_y;
        return ASI_SUCCESS;
    });
}

ASI_ERROR_CODE ASIStartExposure(int iCameraID, ASI_BOOL bIsDark) {
    return camera_call("ASIStartExposure", iCameraID, [&](AsiCamera& camera) {
        if (camera.exposure_status == ASI_EXP_WORKING) return ASI_ERROR_EXPOSURE_IN_PROGRESS;
        camera.exposure_status = ASI_EXP_WORKING;  // it ends only when a case sets the status
        camera.last_dark = bIsDark == ASI_TRUE;
        return ASI_SUCCESS;
    });
}

ASI_ERROR_CODE ASIStopExposure(int iCameraID) {
    if (const auto hook = std::exchange(asi().inside_stop, nullptr)) hook();
    return camera_call("ASIStopExposure", iCameraID, [&](AsiCamera& camera) {
        // A stopped exposure has no frame to read: FAILED, the harsher of the two answers.
        if (camera.exposure_status == ASI_EXP_WORKING) camera.exposure_status = ASI_EXP_FAILED;
        return ASI_SUCCESS;
    });
}

ASI_ERROR_CODE ASIGetExpStatus(int iCameraID, ASI_EXPOSURE_STATUS* pExpStatus) {
    // A pulled camera's status read still succeeds and reports FAILED: the #1667 rig answer during an exposure.
    auto* pulled = find_camera(iCameraID);
    if (pulled != nullptr && !pulled->listed && pulled->open) {
        if (const auto code = enter(asi(), "ASIGetExpStatus", iCameraID)) return static_cast<ASI_ERROR_CODE>(*code);
        put_raw(*pExpStatus, static_cast<int>(ASI_EXP_FAILED));
        return ASI_SUCCESS;
    }
    return camera_call("ASIGetExpStatus", iCameraID, [&](AsiCamera& camera) {
        put_raw(*pExpStatus, camera.exposure_status);
        return ASI_SUCCESS;
    });
}

ASI_ERROR_CODE ASIGetDataAfterExp(int iCameraID, unsigned char* pBuffer, long lBuffSize) {
    return camera_call("ASIGetDataAfterExp", iCameraID, [&](AsiCamera& camera) {
        if (camera.exposure_status != ASI_EXP_SUCCESS) return ASI_ERROR_GENERAL_ERROR;
        if (lBuffSize < static_cast<long>(camera.frame.size())) return ASI_ERROR_BUFFER_TOO_SMALL;
        std::copy(camera.frame.begin(), camera.frame.end(), pBuffer);
        camera.exposure_status = ASI_EXP_IDLE;
        return ASI_SUCCESS;
    });
}

ASI_ERROR_CODE ASIPulseGuideOn(int iCameraID, ASI_GUIDE_DIRECTION direction) {
    return camera_call("ASIPulseGuideOn", iCameraID, [&](AsiCamera& camera) {
        if (camera.info.ST4Port != ASI_TRUE) return ASI_ERROR_GENERAL_ERROR;
        camera.guide_pulses.emplace_back(direction, true);
        return ASI_SUCCESS;
    });
}

ASI_ERROR_CODE ASIPulseGuideOff(int iCameraID, ASI_GUIDE_DIRECTION direction) {
    return camera_call("ASIPulseGuideOff", iCameraID, [&](AsiCamera& camera) {
        if (camera.info.ST4Port != ASI_TRUE) return ASI_ERROR_GENERAL_ERROR;
        camera.guide_pulses.emplace_back(direction, false);
        return ASI_SUCCESS;
    });
}

ASI_ERROR_CODE ASIGetSerialNumber(int iCameraID, ASI_SN* pSN) {
    return camera_call("ASIGetSerialNumber", iCameraID, [&](AsiCamera& camera) {
        if (!camera.has_serial) return ASI_ERROR_GENERAL_ERROR;
        *pSN = camera.serial;
        return ASI_SUCCESS;
    });
}

char* ASIGetSDKVersion() {
    enter(asi(), "ASIGetSDKVersion", -1);
    return const_cast<char*>(asi().sdk_version);  // NOLINT(cppcoreguidelines-pro-type-const-cast): the C signature
}

// ---- EAF_focuser.h ---------------------------------------------------------------------------------------------

int EAFGetNum() { return accessory_num(eaf(), "EAFGetNum"); }

EAF_ERROR_CODE EAFGetID(int index, int* ID) {
    return static_cast<EAF_ERROR_CODE>(accessory_get_id(eaf(), "EAFGetID", index, ID));
}

EAF_ERROR_CODE EAFGetProperty(int ID, EAF_INFO* pInfo) {
    if (const auto code = enter(eaf(), "EAFGetProperty", ID)) return static_cast<EAF_ERROR_CODE>(*code);
    auto* unit = find_unit(eaf().units, ID);
    if (unit == nullptr) return EAF_ERROR_INVALID_ID;
    if (!unit->listed) return EAF_ERROR_REMOVED;
    *pInfo = unit->info;
    return EAF_SUCCESS;
}

EAF_ERROR_CODE EAFOpen(int ID) { return static_cast<EAF_ERROR_CODE>(accessory_open(eaf(), "EAFOpen", ID)); }

EAF_ERROR_CODE EAFClose(int ID) { return static_cast<EAF_ERROR_CODE>(accessory_close(eaf(), "EAFClose", ID)); }

namespace {
template <class Body>
EAF_ERROR_CODE eaf_call(const char* fn, int id, Body&& body) {
    return static_cast<EAF_ERROR_CODE>(accessory_call(eaf(), fn, id, EAF_ERROR_CLOSED, std::forward<Body>(body)));
}
}  // namespace

EAF_ERROR_CODE EAFGetSerialNumber(int ID, EAF_SN* pSN) {
    return eaf_call("EAFGetSerialNumber", ID, [&](EafUnit& unit) { return write_serial(unit, pSN); });
}

EAF_ERROR_CODE EAFIsMoving(int ID, bool* pbVal, bool* pbHandControl) {
    return eaf_call("EAFIsMoving", ID, [&](EafUnit& unit) {
        *pbVal = unit.moving;
        *pbHandControl = unit.hand_control;
        return 0;
    });
}

EAF_ERROR_CODE EAFGetPosition(int ID, int* piStep) {
    return eaf_call("EAFGetPosition", ID, [&](EafUnit& unit) {
        *piStep = unit.position;
        return 0;
    });
}

EAF_ERROR_CODE EAFMove(int ID, int iStep) {
    return eaf_call("EAFMove", ID, [&](EafUnit& unit) {
        if (iStep < 0 || iStep > unit.max_step) return kInvalidValue;
        unit.moving = true;  // the position changes only when a case finishes the move
        return 0;
    });
}

EAF_ERROR_CODE EAFStop(int ID) {
    return eaf_call("EAFStop", ID, [&](EafUnit& unit) {
        unit.moving = false;
        return 0;
    });
}

EAF_ERROR_CODE EAFResetPostion(int ID, int iStep) {
    return eaf_call("EAFResetPostion", ID, [&](EafUnit& unit) {
        if (unit.moving) return kMoving;
        if (iStep < 0 || iStep > unit.max_step) return kInvalidValue;
        unit.position = iStep;
        return 0;
    });
}

EAF_ERROR_CODE EAFGetMaxStep(int ID, int* piVal) {
    return eaf_call("EAFGetMaxStep", ID, [&](EafUnit& unit) {
        *piVal = unit.max_step;
        return 0;
    });
}

EAF_ERROR_CODE EAFSetMaxStep(int ID, int iVal) {
    return eaf_call("EAFSetMaxStep", ID, [&](EafUnit& unit) {
        if (unit.moving) return kMoving;
        if (iVal <= 0 || iVal > unit.step_range) return kInvalidValue;
        unit.max_step = iVal;
        return 0;
    });
}

EAF_ERROR_CODE EAFStepRange(int ID, int* piVal) {
    return eaf_call("EAFStepRange", ID, [&](EafUnit& unit) {
        *piVal = unit.step_range;
        return 0;
    });
}

EAF_ERROR_CODE EAFGetTemp(int ID, float* pfTemp) {
    return eaf_call("EAFGetTemp", ID, [&](EafUnit& unit) {
        *pfTemp = unit.temperature;
        return 0;
    });
}

EAF_ERROR_CODE EAFGetFirmwareVersion(int ID, unsigned char* major, unsigned char* minor, unsigned char* build) {
    return eaf_call("EAFGetFirmwareVersion", ID,
                    [&](EafUnit& unit) { return write_firmware(unit, major, minor, build); });
}

EAF_ERROR_CODE EAFGetType(int ID, EAF_TYPE* pEAFType) {
    return eaf_call("EAFGetType", ID, [&](EafUnit& unit) {
        *pEAFType = unit.type;
        return 0;
    });
}

char* EAFGetSDKVersion() {
    enter(eaf(), "EAFGetSDKVersion", -1);
    return const_cast<char*>(eaf().sdk_version);  // NOLINT(cppcoreguidelines-pro-type-const-cast): the C signature
}

// ---- EFW_filter.h ----------------------------------------------------------------------------------------------

int EFWGetNum() { return accessory_num(efw(), "EFWGetNum"); }

EFW_ERROR_CODE EFWGetID(int index, int* ID) {
    return static_cast<EFW_ERROR_CODE>(accessory_get_id(efw(), "EFWGetID", index, ID));
}

EFW_ERROR_CODE EFWGetProperty(int ID, EFW_INFO* pInfo) {
    if (const auto code = enter(efw(), "EFWGetProperty", ID)) return static_cast<EFW_ERROR_CODE>(*code);
    auto* unit = find_unit(efw().units, ID);
    if (unit == nullptr) return EFW_ERROR_INVALID_ID;
    if (!unit->listed) return EFW_ERROR_REMOVED;
    *pInfo = unit->info;
    if (!unit->open) pInfo->slotNum = 0;  // the header: "SlotNum is 0 if not opened"
    return EFW_SUCCESS;
}

EFW_ERROR_CODE EFWOpen(int ID) { return static_cast<EFW_ERROR_CODE>(accessory_open(efw(), "EFWOpen", ID)); }

EFW_ERROR_CODE EFWClose(int ID) { return static_cast<EFW_ERROR_CODE>(accessory_close(efw(), "EFWClose", ID)); }

namespace {
template <class Body>
EFW_ERROR_CODE efw_call(const char* fn, int id, Body&& body) {
    return static_cast<EFW_ERROR_CODE>(accessory_call(efw(), fn, id, EFW_ERROR_CLOSED, std::forward<Body>(body)));
}
}  // namespace

EFW_ERROR_CODE EFWGetSerialNumber(int ID, EFW_SN* pSN) {
    return efw_call("EFWGetSerialNumber", ID, [&](EfwUnit& unit) { return write_serial(unit, pSN); });
}

EFW_ERROR_CODE EFWGetPosition(int ID, int* pPosition) {
    return efw_call("EFWGetPosition", ID, [&](EfwUnit& unit) {
        *pPosition = unit.moving ? -1 : unit.position;
        return 0;
    });
}

EFW_ERROR_CODE EFWSetPosition(int ID, int Position) {
    return efw_call("EFWSetPosition", ID, [&](EfwUnit& unit) {
        if (unit.moving) return kMoving;
        if (Position < 0 || Position >= unit.info.slotNum) return kInvalidValue;
        unit.position = Position;
        unit.moving = true;  // reads -1 until a case finishes the move
        return 0;
    });
}

EFW_ERROR_CODE EFWSetDirection(int ID, bool bUnidirectional) {
    return efw_call("EFWSetDirection", ID, [&](EfwUnit& unit) {
        unit.unidirectional = bUnidirectional;
        return 0;
    });
}

EFW_ERROR_CODE EFWGetDirection(int ID, bool* bUnidirectional) {
    return efw_call("EFWGetDirection", ID, [&](EfwUnit& unit) {
        *bUnidirectional = unit.unidirectional;
        return 0;
    });
}

EFW_ERROR_CODE EFWCalibrate(int ID) {
    return efw_call("EFWCalibrate", ID, [&](EfwUnit& unit) {
        if (unit.moving) return kMoving;
        unit.moving = true;
        return 0;
    });
}

EFW_ERROR_CODE EFWGetHWErrorCode(int ID, int* pErrCode) {
    return efw_call("EFWGetHWErrorCode", ID, [&](EfwUnit& unit) {
        *pErrCode = unit.hardware_error;
        return 0;
    });
}

EFW_ERROR_CODE EFWGetFirmwareVersion(int ID, unsigned char* major, unsigned char* minor, unsigned char* build) {
    return efw_call("EFWGetFirmwareVersion", ID,
                    [&](EfwUnit& unit) { return write_firmware(unit, major, minor, build); });
}

char* EFWGetSDKVersion() {
    enter(efw(), "EFWGetSDKVersion", -1);
    return const_cast<char*>(efw().sdk_version);  // NOLINT(cppcoreguidelines-pro-type-const-cast): the C signature
}

// ---- CAA_API.h -------------------------------------------------------------------------------------------------

int CAAGetNum() { return accessory_num(caa(), "CAAGetNum"); }

CAA_ERROR_CODE CAAGetID(int index, int* ID) {
    return static_cast<CAA_ERROR_CODE>(accessory_get_id(caa(), "CAAGetID", index, ID));
}

CAA_ERROR_CODE CAAGetProperty(int ID, CAA_INFO* pInfo) {
    if (const auto code = enter(caa(), "CAAGetProperty", ID)) return static_cast<CAA_ERROR_CODE>(*code);
    auto* unit = find_unit(caa().units, ID);
    if (unit == nullptr) return CAA_ERROR_INVALID_ID;
    if (!unit->listed) return CAA_ERROR_REMOVED;
    *pInfo = unit->info;
    return CAA_SUCCESS;
}

CAA_ERROR_CODE CAAOpen(int ID) { return static_cast<CAA_ERROR_CODE>(accessory_open(caa(), "CAAOpen", ID)); }

CAA_ERROR_CODE CAAClose(int ID) { return static_cast<CAA_ERROR_CODE>(accessory_close(caa(), "CAAClose", ID)); }

namespace {
template <class Body>
CAA_ERROR_CODE caa_call(const char* fn, int id, Body&& body) {
    return static_cast<CAA_ERROR_CODE>(accessory_call(caa(), fn, id, CAA_ERROR_CLOSED, std::forward<Body>(body)));
}

bool in_circle(float angle) { return angle >= 0.0F && angle <= 360.0F; }
}  // namespace

CAA_ERROR_CODE CAAGetSerialNumber(int ID, CAA_SN* pSN) {
    return caa_call("CAAGetSerialNumber", ID, [&](CaaUnit& unit) { return write_serial(unit, pSN); });
}

CAA_ERROR_CODE CAAIsMoving(int ID, bool* pbVal, bool* pbHandControl) {
    return caa_call("CAAIsMoving", ID, [&](CaaUnit& unit) {
        *pbVal = unit.moving;
        *pbHandControl = unit.hand_control;
        return 0;
    });
}

CAA_ERROR_CODE CAAGetDegree(int ID, float* piAngle) {
    return caa_call("CAAGetDegree", ID, [&](CaaUnit& unit) {
        *piAngle = unit.degree;
        return 0;
    });
}

CAA_ERROR_CODE CAAMove(int ID, float iAngle) {
    return caa_call("CAAMove", ID, [&](CaaUnit& unit) {
        if (!in_circle(unit.degree + iAngle)) return static_cast<int>(CAA_ERROR_OUT_RANGE);
        unit.moving = true;  // the angle changes only when a case finishes the move
        return 0;
    });
}

CAA_ERROR_CODE CAAMoveTo(int ID, float iAngle) {
    return caa_call("CAAMoveTo", ID, [&](CaaUnit& unit) {
        if (!in_circle(iAngle)) return static_cast<int>(CAA_ERROR_OUT_RANGE);
        unit.moving = true;
        return 0;
    });
}

CAA_ERROR_CODE CAAMoveToMechanical(int ID, float iAngle) {
    return caa_call("CAAMoveToMechanical", ID, [&](CaaUnit& unit) {
        if (!in_circle(iAngle)) return static_cast<int>(CAA_ERROR_OUT_RANGE);
        unit.moving = true;
        return 0;
    });
}

CAA_ERROR_CODE CAAStop(int ID) {
    return caa_call("CAAStop", ID, [&](CaaUnit& unit) {
        unit.moving = false;
        return 0;
    });
}

CAA_ERROR_CODE CAACurDegree(int ID, float iAngle) {
    return caa_call("CAACurDegree", ID, [&](CaaUnit& unit) {
        if (unit.moving) return kMoving;
        if (!in_circle(iAngle)) return static_cast<int>(CAA_ERROR_OUT_RANGE);
        unit.degree = iAngle;
        return 0;
    });
}

CAA_ERROR_CODE CAAGetMaxDegree(int ID, float* piAngle) {
    return caa_call("CAAGetMaxDegree", ID, [&](CaaUnit& unit) {
        *piAngle = unit.max_degree;
        return 0;
    });
}

CAA_ERROR_CODE CAAGetTemp(int ID, float* pfTemp) {
    return caa_call("CAAGetTemp", ID, [&](CaaUnit& unit) {
        if (unit.hand_control) {
            *pfTemp = -273.0F;
            return kGeneralError;
        }
        *pfTemp = unit.temperature;
        return 0;
    });
}

CAA_ERROR_CODE CAAGetReverse(int ID, bool* pbVal) {
    return caa_call("CAAGetReverse", ID, [&](CaaUnit& unit) {
        *pbVal = unit.reverse;
        return 0;
    });
}

CAA_ERROR_CODE CAASetReverse(int ID, bool bVal) {
    return caa_call("CAASetReverse", ID, [&](CaaUnit& unit) {
        unit.reverse = bVal;
        return 0;
    });
}

CAA_ERROR_CODE CAAGetFirmwareVersion(int ID, unsigned char* major, unsigned char* minor, unsigned char* build) {
    return caa_call("CAAGetFirmwareVersion", ID,
                    [&](CaaUnit& unit) { return write_firmware(unit, major, minor, build); });
}

CAA_ERROR_CODE CAAGetType(int ID, CAA_TYPE* pCAAType) {
    return caa_call("CAAGetType", ID, [&](CaaUnit& unit) {
        *pCAAType = unit.type;
        return 0;
    });
}

char* CAAGetSDKVersion() {
    enter(caa(), "CAAGetSDKVersion", -1);
    return const_cast<char*>(caa().sdk_version);  // NOLINT(cppcoreguidelines-pro-type-const-cast): the C signature
}
