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

#include <ASICamera2.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/sdk_text.h>
#include <alpacacore/vendor/zwo/zwo_sdk_wrapper.h>

#include <iomanip>
#include <sstream>

namespace alpacacore::vendor::zwo {

namespace {

ZWOImageType from_asi_image_type(ASI_IMG_TYPE type) {
    switch (type) {
    case ASI_IMG_RAW8:
        return ZWOImageType::Raw8;
    case ASI_IMG_RGB24:
        return ZWOImageType::Rgb24;
    case ASI_IMG_RAW16:
        return ZWOImageType::Raw16;
    case ASI_IMG_Y8:
        return ZWOImageType::Y8;
    default:
        return ZWOImageType::Unknown;
    }
}

ASI_IMG_TYPE to_asi_image_type(ZWOImageType type) {
    switch (type) {
    case ZWOImageType::Raw8:
        return ASI_IMG_RAW8;
    case ZWOImageType::Rgb24:
        return ASI_IMG_RGB24;
    case ZWOImageType::Raw16:
        return ASI_IMG_RAW16;
    case ZWOImageType::Y8:
        return ASI_IMG_Y8;
    case ZWOImageType::Unknown:
        throw AlpacaException("Unsupported ZWO image format", AlpacaError::DriverException);
    }
    throw AlpacaException("Unsupported ZWO image format", AlpacaError::DriverException);
}

// The raw int the SDK wrote (util::sdk_raw): ASI_BAYER_PATTERN names only 0..3, so a newer value is not one to load.
ZWOBayerPattern from_asi_bayer_pattern(int pattern) {
    switch (pattern) {
    case ASI_BAYER_RG:
        return ZWOBayerPattern::RG;
    case ASI_BAYER_BG:
        return ZWOBayerPattern::BG;
    case ASI_BAYER_GR:
        return ZWOBayerPattern::GR;
    case ASI_BAYER_GB:
        return ZWOBayerPattern::GB;
    default:
        return ZWOBayerPattern::None;
    }
}

// The raw int the SDK wrote (util::sdk_raw), as from_asi_bayer_pattern().
ZWOExposureStatus from_asi_exposure_status(int status) {
    switch (status) {
    case ASI_EXP_IDLE:
        return ZWOExposureStatus::Idle;
    case ASI_EXP_WORKING:
        return ZWOExposureStatus::Working;
    case ASI_EXP_SUCCESS:
        return ZWOExposureStatus::Success;
    case ASI_EXP_FAILED:
        return ZWOExposureStatus::Failed;
    default:
        return ZWOExposureStatus::Failed;
    }
}

ASI_GUIDE_DIRECTION to_asi_guide_direction(ZWOGuideDirection direction) {
    switch (direction) {
    case ZWOGuideDirection::North:
        return ASI_GUIDE_NORTH;
    case ZWOGuideDirection::South:
        return ASI_GUIDE_SOUTH;
    case ZWOGuideDirection::East:
        return ASI_GUIDE_EAST;
    case ZWOGuideDirection::West:
        return ASI_GUIDE_WEST;
    }
    return ASI_GUIDE_NORTH;
}

std::optional<ZWOControlType> to_control_type(ASI_CONTROL_TYPE type) {
    switch (type) {
    case ASI_GAIN:
        return ZWOControlType::Gain;
    case ASI_EXPOSURE:
        return ZWOControlType::Exposure;
    case ASI_OFFSET:
        return ZWOControlType::Offset;
    case ASI_TEMPERATURE:
        return ZWOControlType::Temperature;
    case ASI_COOLER_ON:
        return ZWOControlType::CoolerOn;
    case ASI_COOLER_POWER_PERC:
        return ZWOControlType::CoolerPower;
    case ASI_TARGET_TEMP:
        return ZWOControlType::TargetTemperature;
    case ASI_HIGH_SPEED_MODE:
        return ZWOControlType::HighSpeedMode;
    case ASI_ANTI_DEW_HEATER:
        return ZWOControlType::AntiDewHeater;
    case ASI_BANDWIDTHOVERLOAD:
        return ZWOControlType::BandwidthOverload;
    default:
        return std::nullopt;
    }
}

ASI_CONTROL_TYPE to_asi_control_type(ZWOControlType type) {
    switch (type) {
    case ZWOControlType::Gain:
        return ASI_GAIN;
    case ZWOControlType::Exposure:
        return ASI_EXPOSURE;
    case ZWOControlType::Offset:
        return ASI_OFFSET;
    case ZWOControlType::Temperature:
        return ASI_TEMPERATURE;
    case ZWOControlType::CoolerOn:
        return ASI_COOLER_ON;
    case ZWOControlType::CoolerPower:
        return ASI_COOLER_POWER_PERC;
    case ZWOControlType::TargetTemperature:
        return ASI_TARGET_TEMP;
    case ZWOControlType::HighSpeedMode:
        return ASI_HIGH_SPEED_MODE;
    case ZWOControlType::AntiDewHeater:
        return ASI_ANTI_DEW_HEATER;
    case ZWOControlType::BandwidthOverload:
        return ASI_BANDWIDTHOVERLOAD;
    }
    return ASI_GAIN;
}

std::string error_code_to_string(ASI_ERROR_CODE code) {
    switch (code) {
        case ASI_ERROR_INVALID_INDEX:
            return "ASI_ERROR_INVALID_INDEX";
        case ASI_ERROR_INVALID_ID:
            return "ASI_ERROR_INVALID_ID";
        case ASI_ERROR_INVALID_CONTROL_TYPE:
            return "ASI_ERROR_INVALID_CONTROL_TYPE";
        case ASI_ERROR_CAMERA_CLOSED:
            return "ASI_ERROR_CAMERA_CLOSED";
        case ASI_ERROR_CAMERA_REMOVED:
            return "ASI_ERROR_CAMERA_REMOVED";
        case ASI_ERROR_INVALID_PATH:
            return "ASI_ERROR_INVALID_PATH";
        case ASI_ERROR_INVALID_FILEFORMAT:
            return "ASI_ERROR_INVALID_FILEFORMAT";
        case ASI_ERROR_INVALID_SIZE:
            return "ASI_ERROR_INVALID_SIZE";
        case ASI_ERROR_INVALID_IMGTYPE:
            return "ASI_ERROR_INVALID_IMGTYPE";
        case ASI_ERROR_OUTOF_BOUNDARY:
            return "ASI_ERROR_OUTOF_BOUNDARY";
        case ASI_ERROR_TIMEOUT:
            return "ASI_ERROR_TIMEOUT";
        case ASI_ERROR_INVALID_SEQUENCE:
            return "ASI_ERROR_INVALID_SEQUENCE";
        case ASI_ERROR_BUFFER_TOO_SMALL:
            return "ASI_ERROR_BUFFER_TOO_SMALL";
        case ASI_ERROR_VIDEO_MODE_ACTIVE:
            return "ASI_ERROR_VIDEO_MODE_ACTIVE";
        case ASI_ERROR_EXPOSURE_IN_PROGRESS:
            return "ASI_ERROR_EXPOSURE_IN_PROGRESS";
        case ASI_ERROR_GENERAL_ERROR:
            return "ASI_ERROR_GENERAL_ERROR";
        case ASI_ERROR_INVALID_MODE:
            return "ASI_ERROR_INVALID_MODE";
        case ASI_ERROR_GPS_NOT_SUPPORTED:
            return "ASI_ERROR_GPS_NOT_SUPPORTED";
        case ASI_ERROR_GPS_VER_ERR:
            return "ASI_ERROR_GPS_VER_ERR";
        case ASI_ERROR_GPS_FPGA_ERR:
            return "ASI_ERROR_GPS_FPGA_ERR";
        case ASI_ERROR_GPS_PARAM_OUT_OF_RANGE:
            return "ASI_ERROR_GPS_PARAM_OUT_OF_RANGE";
        case ASI_ERROR_GPS_DATA_INVALID:
            return "ASI_ERROR_GPS_DATA_INVALID";
        default:
            return "ASI_ERROR_UNKNOWN";
    }
}

int map_error_code(ASI_ERROR_CODE code) {
    switch (code) {
    case ASI_ERROR_INVALID_INDEX:
    case ASI_ERROR_INVALID_ID:
    case ASI_ERROR_INVALID_CONTROL_TYPE:
    case ASI_ERROR_INVALID_SIZE:
    case ASI_ERROR_INVALID_IMGTYPE:
    case ASI_ERROR_OUTOF_BOUNDARY:
    case ASI_ERROR_INVALID_MODE:
        return AlpacaError::InvalidValue;
    case ASI_ERROR_CAMERA_CLOSED:
    case ASI_ERROR_CAMERA_REMOVED:
        return AlpacaError::NotConnected;
    case ASI_ERROR_EXPOSURE_IN_PROGRESS:
    case ASI_ERROR_VIDEO_MODE_ACTIVE:
        return AlpacaError::InvalidOperation;
    default:
        return AlpacaError::DriverException;
    }
}

// Issue #1667, decision 0009 rule 2a: the bridge passes only enumerated ids, so ASI_ERROR_INVALID_ID on a per-device
// call means the id is gone (NotConnected, a lost link), like CAMERA_CLOSED and CAMERA_REMOVED. ASIOpenCamera keeps
// InvalidValue for an id it does not know.
// Rig result (#1667): on an ASI6200MM Pro with ASI SDK 1.41.0.0 on an arm64 single-board computer, the first per-device
// call after a physical unplug returned ASI_ERROR_GENERAL_ERROR (error 1280) in one attempt and success in another,
// never one of these removal codes. GENERAL_ERROR stays DriverException; the table then asks camera_listed(), so a
// generic failure on a camera the SDK no longer enumerates is a loss (below).
void throw_on_error(ASI_ERROR_CODE code, const std::string& context, int invalid_id_code = AlpacaError::NotConnected) {
    if (code == ASI_SUCCESS) {
        return;
    }
    const int mapped = code == ASI_ERROR_INVALID_ID ? invalid_id_code : map_error_code(code);
    throw AlpacaException(context + ": " + error_code_to_string(code), mapped);
}

bool is_removal_code(ASI_ERROR_CODE code) {
    return code == ASI_ERROR_INVALID_ID || code == ASI_ERROR_CAMERA_CLOSED || code == ASI_ERROR_CAMERA_REMOVED;
}

std::string read_serial_number(int camera_id) {
    ASI_SN sn{};
    throw_on_error(ASIGetSerialNumber(camera_id, &sn), "ASIGetSerialNumber");
    std::ostringstream oss;
    for (unsigned char byte : sn.id) {
        oss << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(byte);
    }
    return oss.str();
}

// Whether the SDK still enumerates @p camera_id (issue #1667). ASIGetNumOfConnectedCameras rescans the bus, so a pulled
// camera is gone from it while its stale handle still answers a generic error. A slot the SDK cannot read may be this
// camera, so it proves nothing: the camera counts as listed. On the rig (issue #1667, 2026-11-03) the rescan after an
// ASI2600MM Pro pull left an open ASI120MM Mini mid-exposure alone: its handle, id and frame were unaffected.
bool camera_listed(int camera_id) {
    const int count = ASIGetNumOfConnectedCameras();
    for (int slot = 0; slot < count; ++slot) {
        ASI_CAMERA_INFO info{};
        if (ASIGetCameraProperty(&info, slot) != ASI_SUCCESS || info.CameraID == camera_id) {
            return true;
        }
    }
    return false;
}

// A failure code that names no cause (ASI_ERROR_GENERAL_ERROR and the other DriverException codes): the table checks
// the enumeration after one.
bool is_generic_code(ASI_ERROR_CODE code) {
    return code != ASI_SUCCESS && map_error_code(code) == AlpacaError::DriverException;
}

// The SDK needs ASIInitCamera once after every ASIOpenCamera, so the table's real open does both: a handle that
// opened but did not initialise is closed before the error propagates.
void open_and_init(int camera_id) {
    throw_on_error(ASIOpenCamera(camera_id), "ASIOpenCamera", AlpacaError::InvalidValue);
    const ASI_ERROR_CODE code = ASIInitCamera(camera_id);
    if (code != ASI_SUCCESS) {
        ASICloseCamera(camera_id);
        throw_on_error(code, "ASIInitCamera");
    }
}

// One enumeration slot for read_zwo_camera_slots(): false, with the SDK error name, when the slot cannot be read.
bool read_camera_slot(int slot, ASI_CAMERA_INFO& info, std::string& error) {
    const ASI_ERROR_CODE code = ASIGetCameraProperty(&info, slot);
    if (code != ASI_SUCCESS) {
        error = error_code_to_string(code);
        return false;
    }
    return true;
}

// `out` is a by-value parameter, not a local: gcov charges a returned local's exception cleanup to the closing
// brace, a line no case can reach (#2878, as #2894).
ZWOCameraInfo convert_camera_info(const ASI_CAMERA_INFO& info, ZWOCameraInfo out = {}) {
    out.camera_id = info.CameraID;
    out.name = util::sdk_text(info.Name);
    out.max_width = static_cast<int>(info.MaxWidth);
    out.max_height = static_cast<int>(info.MaxHeight);
    out.is_color = (info.IsColorCam == ASI_TRUE);
    out.bayer_pattern = from_asi_bayer_pattern(util::sdk_raw(info.BayerPattern));
    out.pixel_size_um = info.PixelSize;
    out.has_shutter = (info.MechanicalShutter == ASI_TRUE);
    out.has_st4_port = (info.ST4Port == ASI_TRUE);
    out.has_cooler = (info.IsCoolerCam == ASI_TRUE);
    out.bit_depth = info.BitDepth;
    out.is_usb3 = (info.IsUSB3Camera == ASI_TRUE);

    out.supported_bins.clear();
    for (int i = 0; i < 16; ++i) {
        if (info.SupportedBins[i] <= 0) {
            break;
        }
        out.supported_bins.push_back(info.SupportedBins[i]);
    }

    out.supported_formats.clear();
    for (int i = 0; i < 8; ++i) {
        if (info.SupportedVideoFormat[i] == ASI_IMG_END) {
            break;
        }
        out.supported_formats.push_back(from_asi_image_type(info.SupportedVideoFormat[i]));
    }

    return out;
}

} // namespace

// A per-device call that fails with a generic error, or reports ASI_EXP_FAILED, is checked against the enumeration
// (camera_listed()) inside the same hold: a pulled camera is a lost link though the SDK gave no removal code (#1667).
// Every SDK call runs under the table's one mutex: per-device calls in table_.call(), enumeration and info under
// table_.lock_unchecked(). Two exceptions. ASIGetDataAfterExp is a blocking bulk download: table_.call_unserialised()
// checks the link, then runs with no lock held. ASIStopExposure blocks for up to 3.18 s (#2721):
// table_.call_exclusive() runs it with the mutex released, so another camera's ST4 turn-off is not late (#3910), and
// alone on its own camera. ASIGetSDKVersion returns a static string and takes no lock.
// Calls on two cameras at once: ASICamera2.h says nothing about threads. In libASICamera2.a (1.42) each per-device
// call locks its own camera's entry of one mutex array (MutexCamPt), ASIStopExposure and ASIPulseGuideOff included, so
// the SDK serialises per camera and not across cameras. On a rig (2026-12-29, SDK 1.41) 16 of 16 pulses on an ASI120MM
// Mini ended on time inside the 0.34 s stop of an ASI533MC Pro.
class ZWOSDKWrapper::Impl {
public:
    SharedOpenTable table_{SharedOpenTable::Ops{
        [](int id) { open_and_init(id); },
        [](int id) { throw_on_error(ASICloseCamera(id), "ASICloseCamera"); },
        [](int id) { return read_serial_number(id); },
        [](int id) { return camera_listed(id); },
    }};
};

ZWOSDKWrapper::ZWOSDKWrapper()
    : pimpl_(std::make_unique<Impl>()) {}

ZWOSDKWrapper::~ZWOSDKWrapper() = default;

ZWOSDKWrapper& ZWOSDKWrapper::instance() {
    static ZWOSDKWrapper wrapper;
    return wrapper;
}

std::vector<ZWOCameraInfo> ZWOSDKWrapper::enumerate_cameras(std::vector<ZwoUnreadableSlot>* unreadable) {
    const auto lock = pimpl_->table_.lock_unchecked();
    const int count = ASIGetNumOfConnectedCameras();
    std::vector<ZWOCameraInfo> result;
    if (count <= 0) {
        return result;
    }
    const auto slots = read_zwo_camera_slots<ASI_CAMERA_INFO>(count, read_camera_slot, unreadable);
    result.reserve(slots.size());
    for (const auto& slot : slots) {
        result.push_back(convert_camera_info(slot.info));
        result.back().slot_index = slot.slot;
    }
    return result;
}

std::vector<ZwoEnumeratedCamera> ZWOSDKWrapper::enumerate_identified_cameras(
    const std::string& only_model_name, std::vector<ZwoUnreadableSlot>* unreadable) {
    std::vector<ZwoEnumeratedCamera> result;
    const auto cameras = enumerate_cameras(unreadable);
    result.reserve(cameras.size());
    for (const auto& info : cameras) {
        ZwoEnumeratedCamera camera;
        camera.index = info.slot_index;
        camera.camera_id = info.camera_id;
        camera.name = info.name;
        if (!only_model_name.empty() && trim_zwo_name(info.name) != only_model_name) {
            // Not the model the entry names: leave this body alone, another
            // process may hold it.
            result.push_back(std::move(camera));
            continue;
        }
        // The table's open reads the serial; a held id whose serial changed is retired and reopened here.
        try {
            const auto opened = pimpl_->table_.open(info.camera_id);
            camera.serial = opened.serial;
            try {
                pimpl_->table_.close(info.camera_id, opened.link);
            } catch (const std::exception&) {
                // The serial is already read; a throwing close is not ours to report.
            }
        } catch (const std::exception&) {
            // A body that will not open or read has no usable serial.
            camera.serial.clear();
        }
        result.push_back(std::move(camera));
    }
    return result;
}

bool ZWOSDKWrapper::get_camera_info_by_id(int camera_id, ZWOCameraInfo& info) {
    // Not ASIGetCameraPropertyByID: it answers only for an opened camera
    // (ASI_ERROR_CAMERA_CLOSED otherwise, SDK 1.41 on the Pi rig, issue #738),
    // and the driver looks its camera up before opening it.
    const auto lock = pimpl_->table_.lock_unchecked();
    int count = ASIGetNumOfConnectedCameras();
    for (int i = 0; i < count; ++i) {
        ASI_CAMERA_INFO sdk_info{};
        if (ASIGetCameraProperty(&sdk_info, i) == ASI_SUCCESS && sdk_info.CameraID == camera_id) {
            info = convert_camera_info(sdk_info);
            info.slot_index = i;
            return true;
        }
    }
    return false;
}

bool ZWOSDKWrapper::get_camera_info_by_index(int camera_index, ZWOCameraInfo& info) {
    const auto lock = pimpl_->table_.lock_unchecked();
    ASI_CAMERA_INFO sdk_info{};
    ASI_ERROR_CODE code = ASIGetCameraProperty(&sdk_info, camera_index);
    if (code != ASI_SUCCESS) {
        return false;
    }
    info = convert_camera_info(sdk_info);
    info.slot_index = camera_index;
    return true;
}

SharedOpenTable::Opened ZWOSDKWrapper::open_camera_link(int camera_id) { return pimpl_->table_.open(camera_id); }

void ZWOSDKWrapper::close_camera_link(int camera_id, std::uint64_t link) { pimpl_->table_.close(camera_id, link); }

void ZWOSDKWrapper::with_link(int camera_id, std::uint64_t link, const std::function<void()>& fn) {
    pimpl_->table_.with_link(camera_id, link, fn);
}

std::vector<ZWOControlCaps> ZWOSDKWrapper::get_control_caps(int camera_id) {
    return pimpl_->table_.call(camera_id, [&] {
        int num_controls = 0;
        throw_on_error(ASIGetNumOfControls(camera_id, &num_controls), "ASIGetNumOfControls");
        std::vector<ZWOControlCaps> caps;
        if (num_controls <= 0) {
            return caps;
        }
        caps.reserve(static_cast<std::size_t>(num_controls));
        for (int i = 0; i < num_controls; ++i) {
            ASI_CONTROL_CAPS sdk_caps{};
            throw_on_error(ASIGetControlCaps(camera_id, i, &sdk_caps), "ASIGetControlCaps");
            auto mapped = to_control_type(sdk_caps.ControlType);
            if (!mapped.has_value()) {
                continue;
            }
            ZWOControlCaps caps_entry;
            caps_entry.type = mapped.value();
            caps_entry.name = util::sdk_text(sdk_caps.Name);
            caps_entry.description = util::sdk_text(sdk_caps.Description);
            caps_entry.max_value = sdk_caps.MaxValue;
            caps_entry.min_value = sdk_caps.MinValue;
            caps_entry.default_value = sdk_caps.DefaultValue;
            caps_entry.is_auto_supported = (sdk_caps.IsAutoSupported == ASI_TRUE);
            caps_entry.is_writable = (sdk_caps.IsWritable == ASI_TRUE);
            caps.push_back(std::move(caps_entry));
        }
        return caps;
    });
}

// false: the control is not readable on this camera. A removal code throws (a lost link), and so does a generic code
// on a camera the SDK no longer enumerates, so a temperature or status read cannot hide a pulled cable behind "not
// readable" (issue #1667, decision 0009 rule 2a).
bool ZWOSDKWrapper::get_control_value(int camera_id, ZWOControlType type, long& value, bool& is_auto) {
    ASI_ERROR_CODE code = ASI_SUCCESS;
    return pimpl_->table_.call(
        camera_id,
        [&] {
            ASI_BOOL auto_flag = ASI_FALSE;
            code = ASIGetControlValue(camera_id, to_asi_control_type(type), &value, &auto_flag);
            if (is_removal_code(code)) {
                throw_on_error(code, "ASIGetControlValue");
            }
            if (code != ASI_SUCCESS) {
                return false;
            }
            is_auto = (auto_flag == ASI_TRUE);
            return true;
        },
        [&](bool) { return is_generic_code(code); });
}

void ZWOSDKWrapper::set_control_value(int camera_id, ZWOControlType type, long value, bool is_auto) {
    pimpl_->table_.call(camera_id, [&] {
        ASI_BOOL auto_flag = is_auto ? ASI_TRUE : ASI_FALSE;
        throw_on_error(ASISetControlValue(camera_id, to_asi_control_type(type), value, auto_flag),
                       "ASISetControlValue");
    });
}

ZWOROIFormat ZWOSDKWrapper::get_roi_format(int camera_id) {
    return pimpl_->table_.call(camera_id, [&] {
        int width = 0;
        int height = 0;
        int bin = 1;
        ASI_IMG_TYPE img_type = ASI_IMG_RAW8;
        throw_on_error(ASIGetROIFormat(camera_id, &width, &height, &bin, &img_type), "ASIGetROIFormat");
        ZWOROIFormat format;
        format.width = width;
        format.height = height;
        format.bin = bin;
        format.image_type = from_asi_image_type(img_type);
        return format;
    });
}

void ZWOSDKWrapper::set_roi_format(int camera_id, int width, int height, int bin, ZWOImageType type) {
    pimpl_->table_.call(camera_id, [&] {
        throw_on_error(ASISetROIFormat(camera_id, width, height, bin, to_asi_image_type(type)), "ASISetROIFormat");
    });
}

ZWOStartPos ZWOSDKWrapper::get_start_pos(int camera_id) {
    return pimpl_->table_.call(camera_id, [&] {
        int start_x = 0;
        int start_y = 0;
        throw_on_error(ASIGetStartPos(camera_id, &start_x, &start_y), "ASIGetStartPos");
        return ZWOStartPos{start_x, start_y};
    });
}

void ZWOSDKWrapper::set_start_pos(int camera_id, int start_x, int start_y) {
    pimpl_->table_.call(camera_id,
                        [&] { throw_on_error(ASISetStartPos(camera_id, start_x, start_y), "ASISetStartPos"); });
}

void ZWOSDKWrapper::start_exposure(int camera_id, bool is_dark) {
    pimpl_->table_.call(camera_id, [&] {
        ASI_BOOL dark_flag = is_dark ? ASI_TRUE : ASI_FALSE;
        throw_on_error(ASIStartExposure(camera_id, dark_flag), "ASIStartExposure");
    });
}

void ZWOSDKWrapper::stop_exposure(int camera_id) {
    pimpl_->table_.call_exclusive(camera_id, [&] { throw_on_error(ASIStopExposure(camera_id), "ASIStopExposure"); });
}

// ASI_EXP_FAILED on a camera the SDK no longer enumerates is a pulled cable (NotConnected), not a retryable failure.
ZWOExposureStatus ZWOSDKWrapper::get_exposure_status(int camera_id) {
    return pimpl_->table_.call(
        camera_id,
        [&] {
            ASI_EXPOSURE_STATUS status = ASI_EXP_IDLE;
            throw_on_error(ASIGetExpStatus(camera_id, &status), "ASIGetExpStatus");
            return from_asi_exposure_status(util::sdk_raw(status));
        },
        [](ZWOExposureStatus status) { return status == ZWOExposureStatus::Failed; });
}

void ZWOSDKWrapper::get_data_after_exposure(int camera_id, std::uint8_t* buffer, long buffer_size) {
    // ASIGetDataAfterExp copies a frame the SDK already transferred (8 to 10 ms for an 18 MB frame on the rig,
    // #2721) but takes no timeout, and holding the table's mutex across it would stall every other SDK call
    // (stop_exposure, status polls, other cameras) for as long as it runs. The
    // table checks the link, then runs this with no lock held; a removal code retires the open at once, but the
    // close waits for this download to return (call_unserialised()), so a loss never closes the id under it.
    pimpl_->table_.call_unserialised(
        camera_id, [&] { throw_on_error(ASIGetDataAfterExp(camera_id, buffer, buffer_size), "ASIGetDataAfterExp"); });
}

void ZWOSDKWrapper::pulse_guide_on(int camera_id, ZWOGuideDirection direction) {
    pimpl_->table_.call(camera_id, [&] {
        throw_on_error(ASIPulseGuideOn(camera_id, to_asi_guide_direction(direction)), "ASIPulseGuideOn");
    });
}

void ZWOSDKWrapper::pulse_guide_off(int camera_id, ZWOGuideDirection direction) {
    pimpl_->table_.call(camera_id, [&] {
        throw_on_error(ASIPulseGuideOff(camera_id, to_asi_guide_direction(direction)), "ASIPulseGuideOff");
    });
}

std::string ZWOSDKWrapper::get_serial_number(int camera_id) {
    return pimpl_->table_.call(camera_id, [&] { return read_serial_number(camera_id); });
}

std::string ZWOSDKWrapper::get_sdk_version() {
    const char* version = ASIGetSDKVersion();
    if (!version) {
        return "unknown";
    }
    return version;
}

} // namespace alpacacore::vendor::zwo
