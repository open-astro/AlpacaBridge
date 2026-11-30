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

#include "fake_gphoto_c_api.h"

#include <gphoto2/gphoto2-camera.h>
#include <gphoto2/gphoto2-context.h>
#include <gphoto2/gphoto2-list.h>
#include <gphoto2/gphoto2-result.h>
#include <gphoto2/gphoto2-version.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <map>
#include <memory>
#include <new>
#include <stdexcept>
#include <string_view>
#include <utility>

namespace fixture = alpacacore::test::gphoto_c_api;

struct _GPContext {};
struct _CameraList {
    std::vector<fixture::Device> devices;
};
struct _CameraAbilitiesList {
    std::vector<std::string> models;
};
struct _GPPortInfo {
    std::string path;
};
struct _GPPortInfoList {
    std::vector<_GPPortInfo> ports;
};
struct _CameraPrivateCore {
    std::string model;
    std::string port;
    fixture::Device* device = nullptr;
};
struct _CameraWidget {
    fixture::Widget value;
};
struct _CameraFile {
    fixture::Image image;
};

namespace {

struct FakeGPhoto {
    std::vector<fixture::Device> devices;
    std::map<fixture::Call, int> errors;
    fixture::Resources resources;
    std::optional<fixture::Call> allocation_failure_after;
    bool skip_sleep = false;
    int sleep_calls = 0;
};

FakeGPhoto& fake() {
    static FakeGPhoto state;
    return state;
}

thread_local bool fail_next_allocation = false;

void arm_allocation_failure(fixture::Call call) {
    auto& after = fake().allocation_failure_after;
    if (after == call) {
        after.reset();
        fail_next_allocation = true;
    }
}

int next_result(fixture::Call call) {
    const auto error = fake().errors.extract(call);
    return error.empty() ? GP_OK : error.mapped();
}

template <class T>
int allocate(T** out, fixture::Call call, int& count) {
    *out = nullptr;
    const int result = next_result(call);
    if (result == GP_OK) {
        *out = new T{};
        ++count;
    }
    return result;
}

template <class T>
int release(T* object, int& count) {
    if (object == nullptr) return GP_ERROR_BAD_PARAMETERS;
    delete object;
    --count;
    return GP_OK;
}

template <class T>
bool valid_index(const std::vector<T>& values, int index) {
    return index >= 0 && static_cast<std::size_t>(index) < values.size();
}

}  // namespace

namespace alpacacore::test::gphoto_c_api {

void reset(std::vector<Device> devices) {
    const auto counts = resources();
    if (counts.detection_lists != 0 || counts.abilities_lists != 0 || counts.port_lists != 0 || counts.cameras != 0 ||
        counts.widgets != 0 || counts.files != 0) {
        throw std::logic_error("GPhoto test left a live SDK object");
    }
    fake().devices = std::move(devices);
    fake().errors.clear();
    fake().allocation_failure_after.reset();
    fail_next_allocation = false;
    fake().skip_sleep = false;
    fake().sleep_calls = 0;
}

void fail_next(Call call, int result) { fake().errors.insert_or_assign(call, result); }
void fail_allocation_after(Call read) { fake().allocation_failure_after = read; }
Resources resources() { return fake().resources; }

Device& device(std::string_view port) {
    const auto found = std::ranges::find(fake().devices, port, &Device::port);
    if (found == fake().devices.end()) throw std::logic_error("Unknown fake GPhoto port");
    return *found;
}

void intercept_sleep() { fake().skip_sleep = true; }
int sleep_calls() { return fake().sleep_calls; }

}  // namespace alpacacore::test::gphoto_c_api

extern "C" void* __real__Znwm(std::size_t);
extern "C" void* __wrap__Znwm(std::size_t size) {
    if (std::exchange(fail_next_allocation, false)) {
        throw std::bad_alloc();
    }
    return __real__Znwm(size);
}

extern "C" int __real_nanosleep(const timespec*, timespec*);
extern "C" int __wrap_nanosleep(const timespec* request, timespec* remaining) {
    if (!fake().skip_sleep) return __real_nanosleep(request, remaining);
    ++fake().sleep_calls;
    return 0;
}

extern "C" GPContext* gp_context_new() {
    GPContext* context = nullptr;
    allocate(&context, fixture::Call::ContextNew, fake().resources.contexts);
    return context;
}

extern "C" void gp_context_unref(GPContext* context) { release(context, fake().resources.contexts); }

extern "C" int gp_list_new(CameraList** list) {
    return allocate(list, fixture::Call::ListNew, fake().resources.detection_lists);
}

extern "C" int gp_list_free(CameraList* list) { return release(list, fake().resources.detection_lists); }

extern "C" int gp_camera_autodetect(CameraList* list, GPContext*) {
    const int result = next_result(fixture::Call::Autodetect);
    if (result != GP_OK) return result;
    list->devices = fake().devices;
    return static_cast<int>(list->devices.size());
}

extern "C" int gp_list_count(CameraList* list) { return static_cast<int>(list->devices.size()); }

extern "C" int gp_list_get_name(CameraList* list, int index, const char** name) {
    if (!valid_index(list->devices, index)) return GP_ERROR_BAD_PARAMETERS;
    *name = list->devices[static_cast<std::size_t>(index)].model.c_str();
    return GP_OK;
}

extern "C" int gp_list_get_value(CameraList* list, int index, const char** value) {
    if (!valid_index(list->devices, index)) return GP_ERROR_BAD_PARAMETERS;
    *value = list->devices[static_cast<std::size_t>(index)].port.c_str();
    return GP_OK;
}

extern "C" int gp_camera_new(Camera** camera) {
    *camera = nullptr;
    const int result = next_result(fixture::Call::CameraNew);
    if (result != GP_OK) return result;
    auto allocated = std::make_unique<Camera>();
    allocated->pc = new CameraPrivateCore{};
    *camera = allocated.release();
    ++fake().resources.cameras;
    return GP_OK;
}

extern "C" int gp_camera_unref(Camera* camera) {
    if (camera == nullptr || camera->pc->device != nullptr) return GP_ERROR_BAD_PARAMETERS;
    delete camera->pc;
    return release(camera, fake().resources.cameras);
}

extern "C" int gp_abilities_list_new(CameraAbilitiesList** list) {
    return allocate(list, fixture::Call::AbilitiesNew, fake().resources.abilities_lists);
}

extern "C" int gp_abilities_list_free(CameraAbilitiesList* list) {
    return release(list, fake().resources.abilities_lists);
}

extern "C" int gp_abilities_list_load(CameraAbilitiesList* list, GPContext*) {
    const int result = next_result(fixture::Call::AbilitiesLoad);
    if (result != GP_OK) return result;
    list->models.clear();
    for (const auto& device : fake().devices) {
        if (std::ranges::find(list->models, device.model) == list->models.end()) list->models.push_back(device.model);
    }
    return GP_OK;
}

extern "C" int gp_abilities_list_lookup_model(CameraAbilitiesList* list, const char* model) {
    const auto found = std::ranges::find(list->models, model);
    return found == list->models.end() ? GP_ERROR_MODEL_NOT_FOUND : static_cast<int>(found - list->models.begin());
}

extern "C" int gp_abilities_list_get_abilities(CameraAbilitiesList* list, int index, CameraAbilities* abilities) {
    const int result = next_result(fixture::Call::GetAbilities);
    if (result != GP_OK) return result;
    if (!valid_index(list->models, index)) return GP_ERROR_BAD_PARAMETERS;
    *abilities = {};
    std::snprintf(abilities->model, sizeof(abilities->model), "%s",
                  list->models[static_cast<std::size_t>(index)].c_str());
    abilities->port = GP_PORT_USB;
    return GP_OK;
}

extern "C" int gp_camera_set_abilities(Camera* camera, CameraAbilities abilities) {
    const int result = next_result(fixture::Call::SetAbilities);
    if (result == GP_OK) camera->pc->model = abilities.model;
    return result;
}

extern "C" int gp_port_info_list_new(GPPortInfoList** list) {
    return allocate(list, fixture::Call::PortListNew, fake().resources.port_lists);
}

extern "C" int gp_port_info_list_free(GPPortInfoList* list) { return release(list, fake().resources.port_lists); }

extern "C" int gp_port_info_list_load(GPPortInfoList* list) {
    const int result = next_result(fixture::Call::PortListLoad);
    if (result != GP_OK) return result;
    list->ports.clear();
    for (const auto& device : fake().devices) list->ports.push_back({device.port});
    return GP_OK;
}

extern "C" int gp_port_info_list_lookup_path(GPPortInfoList* list, const char* path) {
    const auto found = std::ranges::find(list->ports, path, &_GPPortInfo::path);
    return found == list->ports.end() ? GP_ERROR_UNKNOWN_PORT : static_cast<int>(found - list->ports.begin());
}

extern "C" int gp_port_info_list_get_info(GPPortInfoList* list, int index, GPPortInfo* info) {
    const int result = next_result(fixture::Call::GetPortInfo);
    if (result != GP_OK) return result;
    if (!valid_index(list->ports, index)) return GP_ERROR_BAD_PARAMETERS;
    *info = &list->ports[static_cast<std::size_t>(index)];
    return GP_OK;
}

extern "C" int gp_camera_set_port_info(Camera* camera, GPPortInfo info) {
    const int result = next_result(fixture::Call::SetPortInfo);
    if (result == GP_OK) camera->pc->port = info->path;
    return result;
}

extern "C" int gp_camera_init(Camera* camera, GPContext*) {
    const int result = next_result(fixture::Call::CameraInit);
    if (result != GP_OK) return result;
    if (camera->pc->device != nullptr) return GP_ERROR_BAD_PARAMETERS;
    const auto found = std::ranges::find_if(fake().devices, [camera](const fixture::Device& device) {
        return device.port == camera->pc->port && device.model == camera->pc->model;
    });
    if (found == fake().devices.end()) return GP_ERROR_IO_USB_FIND;
    camera->pc->device = &*found;
    ++fake().resources.initialized_cameras;
    return GP_OK;
}

extern "C" int gp_camera_exit(Camera* camera, GPContext*) {
    if (camera->pc->device == nullptr) return GP_ERROR_BAD_PARAMETERS;
    camera->pc->device = nullptr;
    --fake().resources.initialized_cameras;
    return GP_OK;
}

extern "C" int gp_camera_get_summary(Camera* camera, CameraText* summary, GPContext*) {
    const int result = next_result(fixture::Call::CameraSummary);
    if (result != GP_OK) return result;
    if (camera->pc->device == nullptr) return GP_ERROR_BAD_PARAMETERS;
    std::snprintf(summary->text, sizeof(summary->text), "%s", camera->pc->device->summary.c_str());
    return GP_OK;
}

extern "C" int gp_camera_get_single_config(Camera* camera, const char* name, CameraWidget** widget, GPContext*) {
    *widget = nullptr;
    const int result = next_result(fixture::Call::WidgetLookup);
    if (result != GP_OK) return result;
    if (camera->pc->device == nullptr) return GP_ERROR_BAD_PARAMETERS;
    const auto& widgets = camera->pc->device->widgets;
    const auto found = widgets.find(name);
    if (found == widgets.end()) return GP_ERROR_BAD_PARAMETERS;
    *widget = new CameraWidget{found->second};
    ++fake().resources.widgets;
    return GP_OK;
}

extern "C" int gp_camera_set_single_config(Camera* camera, const char* name, CameraWidget* widget, GPContext*) {
    const int result = next_result(fixture::Call::WidgetCommit);
    if (result != GP_OK) return result;
    if (camera->pc->device == nullptr) return GP_ERROR_BAD_PARAMETERS;
    auto& widgets = camera->pc->device->widgets;
    const auto found = widgets.find(name);
    if (found == widgets.end() || found->second.type != widget->value.type) return GP_ERROR_BAD_PARAMETERS;
    found->second = widget->value;
    return GP_OK;
}

extern "C" int gp_widget_free(CameraWidget* widget) { return release(widget, fake().resources.widgets); }

extern "C" int gp_widget_get_type(CameraWidget* widget, CameraWidgetType* type) {
    const int result = next_result(fixture::Call::WidgetType);
    if (result == GP_OK) *type = widget->value.type;
    return result;
}

extern "C" int gp_widget_get_value(CameraWidget* widget, void* value) {
    const int result = next_result(fixture::Call::WidgetRead);
    if (result != GP_OK) return result;
    const auto& stored = widget->value.value;
    if (const auto* integer = std::get_if<int>(&stored)) {
        *static_cast<int*>(value) = *integer;
    } else if (const auto* range = std::get_if<float>(&stored)) {
        *static_cast<float*>(value) = *range;
    } else {
        const auto& text = std::get<std::optional<std::string>>(stored);
        *static_cast<const char**>(value) = text ? text->c_str() : nullptr;
    }
    return GP_OK;
}

extern "C" int gp_widget_set_value(CameraWidget* widget, const void* value) {
    const int result = next_result(fixture::Call::WidgetWrite);
    if (result != GP_OK) return result;
    auto& stored = widget->value.value;
    if (auto* integer = std::get_if<int>(&stored)) {
        *integer = *static_cast<const int*>(value);
    } else if (auto* range = std::get_if<float>(&stored)) {
        *range = *static_cast<const float*>(value);
    } else {
        const std::string text(static_cast<const char*>(value));
        const auto& choices = widget->value.choices;
        if (!choices.empty() && std::ranges::find(choices, text) == choices.end()) return GP_ERROR_BAD_PARAMETERS;
        stored = std::optional{text};
    }
    return GP_OK;
}

extern "C" int gp_widget_count_choices(CameraWidget* widget) { return static_cast<int>(widget->value.choices.size()); }

extern "C" int gp_widget_get_choice(CameraWidget* widget, int index, const char** choice) {
    const int result = next_result(fixture::Call::WidgetChoice);
    if (result != GP_OK) return result;
    const auto& choices = widget->value.choices;
    if (!valid_index(choices, index)) return GP_ERROR_BAD_PARAMETERS;
    const auto& value = choices[static_cast<std::size_t>(index)];
    *choice = value ? value->c_str() : nullptr;
    if (*choice != nullptr) {
        arm_allocation_failure(fixture::Call::WidgetChoice);
    }
    return GP_OK;
}

extern "C" int gp_camera_capture(Camera* camera, CameraCaptureType type, CameraFilePath* path, GPContext*) {
    const int result = next_result(fixture::Call::Capture);
    if (result != GP_OK) return result;
    if (camera->pc->device == nullptr || type != GP_CAPTURE_IMAGE) return GP_ERROR_BAD_PARAMETERS;
    auto& image = camera->pc->device->image;
    image.present = true;
    std::snprintf(path->folder, sizeof(path->folder), "%s", image.folder.c_str());
    std::snprintf(path->name, sizeof(path->name), "%s", image.name.c_str());
    return GP_OK;
}

extern "C" int gp_file_new(CameraFile** file) { return allocate(file, fixture::Call::FileNew, fake().resources.files); }
extern "C" int gp_file_unref(CameraFile* file) { return release(file, fake().resources.files); }

extern "C" int gp_camera_file_get(Camera* camera, const char* folder, const char* name, CameraFileType type,
                                  CameraFile* file, GPContext*) {
    const int result = next_result(fixture::Call::FileGet);
    if (result != GP_OK) return result;
    if (camera->pc->device == nullptr || type != GP_FILE_TYPE_NORMAL) return GP_ERROR_BAD_PARAMETERS;
    const auto& image = camera->pc->device->image;
    if (!image.present || image.folder != folder || image.name != name) return GP_ERROR_FILE_NOT_FOUND;
    file->image = image;
    return GP_OK;
}

extern "C" int gp_camera_file_delete(Camera* camera, const char* folder, const char* name, GPContext*) {
    const int result = next_result(fixture::Call::FileDelete);
    if (result != GP_OK) return result;
    if (camera->pc->device == nullptr) return GP_ERROR_BAD_PARAMETERS;
    auto& image = camera->pc->device->image;
    if (!image.present || image.folder != folder || image.name != name) return GP_ERROR_FILE_NOT_FOUND;
    image.present = false;
    return GP_OK;
}

extern "C" int gp_file_get_data_and_size(CameraFile* file, const char** data, unsigned long* size) {
    const int result = next_result(fixture::Call::FileRead);
    if (result == GP_OK) {
        *data = file->image.bytes.empty() ? "" : file->image.bytes.data();
        *size = static_cast<unsigned long>(file->image.bytes.size());
        arm_allocation_failure(fixture::Call::FileRead);
    }
    return result;
}

extern "C" int gp_file_get_mime_type(CameraFile* file, const char** mime) {
    const int result = next_result(fixture::Call::FileMime);
    if (result == GP_OK) *mime = file->image.mime ? file->image.mime->c_str() : nullptr;
    return result;
}

extern "C" int gp_camera_wait_for_event(Camera* camera, int timeout, CameraEventType* type, void** data, GPContext*) {
    *data = nullptr;
    *type = GP_EVENT_TIMEOUT;
    if (camera->pc->device == nullptr) return GP_ERROR_BAD_PARAMETERS;
    auto& device = *camera->pc->device;
    device.last_timeout_ms = timeout;
    if (device.events.empty()) return GP_OK;
    const auto event = device.events.front();
    device.events.pop_front();
    *type = event.type;
    if (!event.payload) return event.result;
    if (event.type != GP_EVENT_FILE_ADDED) {
        *data = std::calloc(1, 1);
        return *data == nullptr ? GP_ERROR_NO_MEMORY : event.result;
    }
    auto* path = static_cast<CameraFilePath*>(std::calloc(1, sizeof(CameraFilePath)));
    if (path == nullptr) return GP_ERROR_NO_MEMORY;
    std::snprintf(path->folder, sizeof(path->folder), "%s", device.image.folder.c_str());
    std::snprintf(path->name, sizeof(path->name), "%s", device.image.name.c_str());
    *data = path;
    return event.result;
}

extern "C" const char** gp_library_version(GPVersionVerbosity) {
    static const char* versions[] = {"2.5.34 fake", nullptr};
    return next_result(fixture::Call::Version) == GP_OK ? versions : nullptr;
}

extern "C" const char* gp_result_as_string(int result) {
    switch (result) {
        case GP_OK:
            return "No error";
        case GP_ERROR_BAD_PARAMETERS:
            return "Bad parameters";
        case GP_ERROR_IO_USB_FIND:
            return "Could not find the USB device";
        default:
            return "Fake libgphoto2 error";
    }
}
