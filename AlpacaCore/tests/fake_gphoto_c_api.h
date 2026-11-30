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

#include <gphoto2/gphoto2-camera.h>

#include <deque>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace alpacacore::test::gphoto_c_api {

struct Widget {
    CameraWidgetType type = GP_WIDGET_TEXT;
    std::variant<std::optional<std::string>, float, int> value = std::optional<std::string>{};
    std::vector<std::optional<std::string>> choices{};
};

struct Image {
    std::string folder = "/store";
    std::string name = "frame.raw";
    std::vector<char> bytes{'r', 'a', 'w'};
    std::optional<std::string> mime = "image/x-raw";
    bool present = false;
};

struct Event {
    CameraEventType type;
    bool payload;
    int result = GP_OK;
};

struct Device {
    std::string model;
    std::string port;
    std::string summary;
    std::map<std::string, Widget, std::less<>> widgets{};
    Image image{};
    std::deque<Event> events{};
    int last_timeout_ms = 0;
};

enum class Call {
    ContextNew,
    ListNew,
    Autodetect,
    CameraNew,
    AbilitiesNew,
    AbilitiesLoad,
    GetAbilities,
    SetAbilities,
    PortListNew,
    PortListLoad,
    GetPortInfo,
    SetPortInfo,
    CameraInit,
    CameraSummary,
    Version,
    WidgetLookup,
    WidgetType,
    WidgetRead,
    WidgetChoice,
    WidgetWrite,
    WidgetCommit,
    Capture,
    FileNew,
    FileGet,
    FileRead,
    FileMime,
    FileDelete,
};

// KNOWN PARITY GAPS: devices and events are supplied by the test. Resource counts track object
// lifetime across devices but do not record individual USB transactions or shutter timing.
struct Resources {
    int contexts = 0;
    int detection_lists = 0;
    int abilities_lists = 0;
    int port_lists = 0;
    int cameras = 0;
    int initialized_cameras = 0;
    int widgets = 0;
    int files = 0;
};

void reset(std::vector<Device> devices);
void fail_next(Call call, int result);
// Once a selected successful read returns, fail the wrapper's next C++ allocation on that thread.
void fail_allocation_after(Call read);
Resources resources();
Device& device(std::string_view port);
void intercept_sleep();
int sleep_calls();

}  // namespace alpacacore::test::gphoto_c_api
