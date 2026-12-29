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
#include <alpacacore/vendor/gphoto/gphoto_sdk_wrapper.h>
#include <gphoto2/gphoto2-camera.h>
#include <gphoto2/gphoto2-context.h>
#include <gphoto2/gphoto2-list.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <new>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_gphoto_c_api.h"

namespace fixture = alpacacore::test::gphoto_c_api;
using alpacacore::vendor::gphoto::GPhotoSDKWrapper;

namespace {

struct CloseCamera {
    GPhotoSDKWrapper& wrapper;
    int handle;
    ~CloseCamera() { wrapper.close_camera(handle); }
};

}  // namespace

TEST_CASE("FakeGPhotoCApi enumerates devices and injects a list allocation failure", "[gphoto][c-api]") {
    fixture::reset({{"Fake Nikon", "usb:001,002", "Nikon summary"}, {"Fake Canon", "usb:001,003", "Canon summary"}});
    const std::unique_ptr<GPContext, decltype(&gp_context_unref)> context(gp_context_new(), gp_context_unref);
    REQUIRE(context);
    CameraList* list = nullptr;
    fixture::fail_next(fixture::Call::ListNew, GP_ERROR_NO_MEMORY);
    CHECK(gp_list_new(&list) == GP_ERROR_NO_MEMORY);
    CHECK(list == nullptr);
    REQUIRE(gp_list_new(&list) == GP_OK);
    const std::unique_ptr<CameraList, decltype(&gp_list_free)> owned(list, gp_list_free);
    REQUIRE(gp_camera_autodetect(list, context.get()) == 2);
    CHECK(gp_list_count(list) == 2);
    const char* second_model = nullptr;
    const char* second_port = nullptr;
    REQUIRE(gp_list_get_name(list, 1, &second_model) == GP_OK);
    REQUIRE(gp_list_get_value(list, 1, &second_port) == GP_OK);
    CHECK(std::string_view(second_model) == "Fake Canon");
    CHECK(std::string_view(second_port) == "usb:001,003");
    CHECK(gp_list_get_name(list, 2, &second_model) == GP_ERROR_BAD_PARAMETERS);
    CHECK(fixture::resources().detection_lists == 1);
}

// #4247: libgphoto2 identifies one camera by bus and device number, both zero-padded decimal.
TEST_CASE("GPhoto SDK wrapper - an idle pull or unseen replug belongs to the opened USB address",
          "[gphoto][c-api][issue4247]") {
    using alpacacore::vendor::gphoto::make_usb_loss_check;
    namespace fs = std::filesystem;
    auto path = (fs::temp_directory_path() / "gphoto-usb-XXXXXX").string();
    REQUIRE(mkdtemp(path.data()) != nullptr);
    struct RemoveTree {
        fs::path root;
        ~RemoveTree() {
            std::error_code ec;
            fs::remove_all(root, ec);
        }
    } tree{path};
    const auto devices = tree.root / "bus" / "usb" / "devices";
    const auto plug = [&](const char* name, int bus, int device) {
        const auto dir = devices / name;
        fs::create_directories(dir);
        std::ofstream(dir / "busnum") << bus << '\n';
        std::ofstream(dir / "devnum") << device << '\n';
    };
    CHECK_FALSE(GPhotoSDKWrapper::instance().make_usb_loss_check("usb:"));
    const std::string port = "usb:008,019";
    CHECK_FALSE(make_usb_loss_check(port, tree.root));  // no sysfs
    plug("8-1", 8, 20);
    plug("9-1", 9, 19);
    CHECK_FALSE(make_usb_loss_check(port, tree.root));  // neither address matches
    plug("8-2", 8, 19);
    for (const auto* invalid : {"ptp:008,019", "usb:", "usb:008", "usb:008,019x", "usb:008,x19"}) {
        CAPTURE(invalid);
        CHECK_FALSE(make_usb_loss_check(invalid, tree.root));
    }
    const auto lost = make_usb_loss_check(port, tree.root);
    REQUIRE(lost);
    fs::remove_all(devices / "8-1");
    fs::remove_all(devices / "9-1");
    CHECK_FALSE(lost());
    SECTION("idle pull or auto power-off") {
        fs::remove_all(devices / "8-2");
        CHECK(lost());
    }
    SECTION("the camera reappears before the first check after the pull") {
        plug("8-2", 8, 21);
        CHECK(lost());
        const auto reconnected = make_usb_loss_check("usb:008,021", tree.root);
        REQUIRE(reconnected);
        CHECK_FALSE(reconnected());
    }
    SECTION("losing access to the entire tree is no evidence of a pull") {
        fs::remove_all(devices);
        CHECK_FALSE(lost());
    }
    SECTION("an unreadable attribute is no evidence of a pull") {
        const auto devnum = devices / "8-2" / "devnum";
        fs::remove(devnum);
        CHECK_FALSE(lost());                   // the device directory remains
        fs::create_symlink("devnum", devnum);  // ELOOP even as root
        CHECK_FALSE(lost());
        CHECK_FALSE(make_usb_loss_check(port, tree.root));
    }
}

TEST_CASE("GPhoto SDK wrapper detects cameras and releases failed initialization stages", "[gphoto][c-api]") {
    using alpacacore::AlpacaException;
    using alpacacore::vendor::gphoto::GPhotoDeviceGoneException;
    using Catch::Matchers::ContainsSubstring;
    fixture::reset({{"Fake Nikon", "usb:001,002", "Nikon summary"}, {"Fake Canon", "usb:001,003", "Canon summary"}});
    auto& wrapper = GPhotoSDKWrapper::instance();

    const auto cameras = wrapper.enumerate_cameras();
    REQUIRE(cameras.size() == 2);
    CHECK(cameras[0].model == "Fake Nikon");
    CHECK(cameras[1].port == "usb:001,003");
    CHECK(fixture::resources().detection_lists == 0);
    CHECK(wrapper.get_gphoto_version() == "2.5.34 fake");
    fixture::fail_next(fixture::Call::Version, GP_ERROR);
    CHECK(wrapper.get_gphoto_version() == "unknown");
    fixture::fail_next(fixture::Call::ListNew, GP_ERROR_NO_MEMORY);
    CHECK_THROWS_WITH(wrapper.enumerate_cameras(), ContainsSubstring("gp_list_new failed"));
    fixture::fail_next(fixture::Call::Autodetect, GP_ERROR_IO_USB_FIND);
    CHECK_THROWS_AS(wrapper.enumerate_cameras(), GPhotoDeviceGoneException);
    CHECK(fixture::resources().detection_lists == 0);

    CHECK_THROWS_WITH(wrapper.open_camera("Wrong model", "usb:001,002"), ContainsSubstring("model not recognized"));
    CHECK_THROWS_WITH(wrapper.open_camera("Fake Nikon", "usb:001,004"), ContainsSubstring("port not found"));
    CHECK_THROWS_AS(wrapper.open_camera("Fake Nikon", "usb:001,003"), GPhotoDeviceGoneException);

    for (const auto stage : {fixture::Call::CameraNew, fixture::Call::AbilitiesNew, fixture::Call::AbilitiesLoad,
                             fixture::Call::GetAbilities, fixture::Call::SetAbilities, fixture::Call::PortListNew,
                             fixture::Call::PortListLoad, fixture::Call::GetPortInfo, fixture::Call::SetPortInfo,
                             fixture::Call::CameraInit}) {
        fixture::fail_next(stage, GP_ERROR);
        CHECK_THROWS_AS(wrapper.open_camera("Fake Nikon", "usb:001,002"), AlpacaException);
        const auto counts = fixture::resources();
        CHECK(counts.cameras == 0);
        CHECK(counts.initialized_cameras == 0);
        CHECK(counts.abilities_lists == 0);
        CHECK(counts.port_lists == 0);
    }

    const int first = wrapper.open_camera("Fake Nikon", "usb:001,002");
    const CloseCamera close_first{wrapper, first};
    const int second = wrapper.open_camera("Fake Canon", "usb:001,003");
    const CloseCamera close_second{wrapper, second};
    CHECK(first != second);
    CHECK(first >= 0);  // the driver reads a negative handle as no camera
    CHECK(second >= 0);
    CHECK(wrapper.get_camera_summary(first) == "Nikon summary");
    CHECK(wrapper.get_camera_summary(second) == "Canon summary");
    fixture::fail_next(fixture::Call::CameraSummary, GP_ERROR);
    CHECK_THROWS_WITH(wrapper.get_camera_summary(second), ContainsSubstring("gp_camera_get_summary failed"));
    wrapper.close_camera(first);
    CHECK_NOTHROW(wrapper.close_camera(first));
    CHECK_THROWS_WITH(wrapper.get_camera_summary(first), ContainsSubstring("Unknown gphoto camera handle"));
    CHECK(wrapper.get_camera_summary(second) == "Canon summary");
}

TEST_CASE("GPhoto SDK wrapper translates widget types and preserves a refused value", "[gphoto][c-api]") {
    using Catch::Matchers::ContainsSubstring;
    fixture::reset({{"Fake Nikon", "usb:001,002", "Nikon summary"}});
    auto& widgets = fixture::device("usb:001,002").widgets;
    widgets.emplace("choice",
                    fixture::Widget{GP_WIDGET_MENU, std::optional<std::string>{"100"}, {"100", std::nullopt, "800"}});
    widgets.emplace("range", fixture::Widget{GP_WIDGET_RANGE, 1.25F});
    widgets.emplace("toggle", fixture::Widget{GP_WIDGET_TOGGLE, 0});
    widgets.emplace("date", fixture::Widget{GP_WIDGET_DATE, 42});
    widgets.emplace("unset", fixture::Widget{});
    auto& wrapper = GPhotoSDKWrapper::instance();
    const int handle = wrapper.open_camera("Fake Nikon", "usb:001,002");
    const CloseCamera close_at_exit{wrapper, handle};

    CHECK(wrapper.has_widget(handle, "choice"));
    CHECK_FALSE(wrapper.has_widget(handle, "absent"));
    fixture::fail_next(fixture::Call::WidgetLookup, GP_ERROR_NOT_SUPPORTED);
    CHECK_FALSE(wrapper.has_widget(handle, "choice"));
    fixture::fail_next(fixture::Call::WidgetLookup, GP_ERROR);
    CHECK_THROWS_WITH(wrapper.has_widget(handle, "choice"), ContainsSubstring("get_single_config failed"));
    CHECK(wrapper.get_choices(handle, "absent").empty());
    CHECK_THROWS_WITH(wrapper.get_text_value(handle, "absent"), ContainsSubstring("Widget not present"));
    CHECK(wrapper.get_choices(handle, "choice") == std::vector<std::string>{"100", "800"});
    fixture::fail_next(fixture::Call::WidgetChoice, GP_ERROR);
    CHECK(wrapper.get_choices(handle, "choice") == std::vector<std::string>{"800"});

    CHECK(wrapper.get_text_value(handle, "range") == "1.25");
    CHECK(wrapper.get_text_value(handle, "date") == "42");
    CHECK(wrapper.get_text_value(handle, "unset").empty());
    CHECK_FALSE(wrapper.get_toggle_value(handle, "toggle"));
    wrapper.set_toggle_value(handle, "toggle", true);
    CHECK(wrapper.get_toggle_value(handle, "toggle"));
    fixture::fail_next(fixture::Call::WidgetWrite, GP_ERROR);
    CHECK_THROWS_WITH(wrapper.set_toggle_value(handle, "toggle", false), ContainsSubstring("toggle=0"));
    CHECK(wrapper.get_toggle_value(handle, "toggle"));
    wrapper.set_toggle_value(handle, "toggle", false);
    CHECK_FALSE(wrapper.get_toggle_value(handle, "toggle"));
    fixture::fail_next(fixture::Call::WidgetRead, GP_ERROR);
    CHECK_THROWS_WITH(wrapper.get_toggle_value(handle, "toggle"), ContainsSubstring("gp_widget_get_value failed"));

    CHECK(wrapper.get_choice_value(handle, "choice") == "100");
    wrapper.set_choice_value(handle, "choice", "800");
    CHECK(wrapper.get_choice_value(handle, "choice") == "800");
    fixture::fail_next(fixture::Call::WidgetCommit, GP_ERROR);
    CHECK_THROWS_WITH(wrapper.set_choice_value(handle, "choice", "100"), ContainsSubstring("Failed to set choice"));
    CHECK(wrapper.get_choice_value(handle, "choice") == "800");
    fixture::fail_next(fixture::Call::WidgetType, GP_ERROR);
    CHECK_THROWS_WITH(wrapper.get_choice_value(handle, "choice"), ContainsSubstring("gp_widget_get_value failed"));
    CHECK(fixture::resources().widgets == 0);
}

TEST_CASE("GPhoto SDK wrapper returns captured bytes and removes stale bulb files", "[gphoto][c-api]") {
    using namespace std::chrono_literals;
    using Catch::Matchers::ContainsSubstring;
    fixture::reset({{"Fake Nikon", "usb:001,002", "Nikon summary"}});
    auto& device = fixture::device("usb:001,002");
    auto& wrapper = GPhotoSDKWrapper::instance();
    const int handle = wrapper.open_camera("Fake Nikon", "usb:001,002");
    const CloseCamera close_at_exit{wrapper, handle};

    const auto result = wrapper.capture_and_download(handle);
    CHECK(result.filename == "frame.raw");
    CHECK(result.data == std::vector<std::uint8_t>{'r', 'a', 'w'});
    CHECK(result.mime_type == "image/x-raw");
    CHECK_FALSE(device.image.present);
    CHECK(fixture::resources().files == 0);

    fixture::fail_next(fixture::Call::Capture, GP_ERROR);
    CHECK_THROWS_WITH(wrapper.capture_and_download(handle), ContainsSubstring("gp_camera_capture failed"));
    for (const auto stage : {fixture::Call::FileNew, fixture::Call::FileGet, fixture::Call::FileRead}) {
        fixture::fail_next(stage, GP_ERROR);
        CHECK_THROWS(wrapper.capture_and_download(handle));
        CHECK(device.image.present);
        CHECK(fixture::resources().files == 0);
    }
    device.image.mime.reset();
    fixture::fail_next(fixture::Call::FileDelete, GP_ERROR);
    CHECK(wrapper.capture_and_download(handle).mime_type.empty());
    CHECK(device.image.present);

    device.events.push_back({GP_EVENT_FILE_ADDED, true});
    wrapper.drain_events(handle, 0ms);
    CHECK_FALSE(device.image.present);
    CHECK_FALSE(wrapper.poll_bulb_file_and_download(handle, 0ms));
    device.image.present = true;
    device.events.push_back({GP_EVENT_FILE_ADDED, true});
    const auto bulb = wrapper.poll_bulb_file_and_download(handle, 0ms);
    REQUIRE(bulb);
    CHECK(bulb->data == result.data);
    CHECK_FALSE(device.image.present);

    device.events.push_back({GP_EVENT_UNKNOWN, true, GP_ERROR});
    CHECK_NOTHROW(wrapper.drain_events(handle, 0ms));
    device.events.push_back({GP_EVENT_UNKNOWN, true, GP_ERROR});
    CHECK_THROWS_WITH(wrapper.poll_bulb_file_and_download(handle, 0ms), ContainsSubstring("wait_for_event failed"));
    device.events.push_back({GP_EVENT_UNKNOWN, true});
    CHECK_FALSE(wrapper.poll_bulb_file_and_download(handle, 0ms));
    device.image.present = true;
    device.events.push_back({GP_EVENT_FILE_ADDED, true});
    fixture::fail_next(fixture::Call::FileDelete, GP_ERROR);
    wrapper.drain_events(handle, 0ms);
    CHECK(device.image.present);
    CHECK(fixture::resources().files == 0);
}

TEST_CASE("GPhoto SDK wrapper frees the choices widget if building the result throws", "[gphoto][c-api]") {
    fixture::reset({{"Fake Nikon", "usb:001,002", "Nikon summary"}});
    auto& device = fixture::device("usb:001,002");
    device.widgets["choice"] = {GP_WIDGET_RADIO, std::optional<std::string>{"100"}, {"100", "800"}};
    auto& wrapper = GPhotoSDKWrapper::instance();
    const int handle = wrapper.open_camera("Fake Nikon", "usb:001,002");
    const CloseCamera close_at_exit{wrapper, handle};

    fixture::fail_allocation_after(fixture::Call::WidgetChoice);
    CHECK_THROWS_AS(wrapper.get_choices(handle, "choice"), std::bad_alloc);
    CHECK(fixture::resources().widgets == 0);
}

TEST_CASE("GPhoto SDK wrapper releases the camera file if building the result throws", "[gphoto][c-api]") {
    fixture::reset({{"Fake Nikon", "usb:001,002", "Nikon summary"}});
    auto& device = fixture::device("usb:001,002");
    device.image.name = "long-enough-to-allocate-a-capture-filename.raw";
    auto& wrapper = GPhotoSDKWrapper::instance();
    const int handle = wrapper.open_camera("Fake Nikon", "usb:001,002");
    const CloseCamera close_at_exit{wrapper, handle};

    fixture::fail_allocation_after(fixture::Call::FileRead);
    CHECK_THROWS_AS(wrapper.capture_and_download(handle), std::bad_alloc);
    CHECK(fixture::resources().files == 0);
    CHECK(device.image.present);
}

TEST_CASE("GPhoto SDK wrapper bounds event timeouts and preserves the hold after a poll error", "[gphoto][c-api]") {
    using namespace std::chrono_literals;
    fixture::reset({{"Fake Nikon", "usb:001,002", "Nikon summary"}});
    auto& device = fixture::device("usb:001,002");
    auto& wrapper = GPhotoSDKWrapper::instance();
    const int handle = wrapper.open_camera("Fake Nikon", "usb:001,002");
    const CloseCamera close_at_exit{wrapper, handle};

    const auto over_limit = std::chrono::milliseconds{std::numeric_limits<int>::max()} + 1h;
    device.image.present = true;
    device.events.push_back({GP_EVENT_FILE_ADDED, true});
    REQUIRE(wrapper.poll_bulb_file_and_download(handle, over_limit));
    CHECK(device.last_timeout_ms == std::numeric_limits<int>::max());

    fixture::intercept_sleep();
    device.events.push_back({GP_EVENT_UNKNOWN, true, GP_ERROR});
    wrapper.drain_events(handle, 1h);
    CHECK(device.last_timeout_ms > 0);
    CHECK(device.last_timeout_ms <= std::chrono::duration_cast<std::chrono::milliseconds>(1h).count());
    CHECK(device.last_timeout_ms >= std::chrono::duration_cast<std::chrono::milliseconds>(1h - 5s).count());
    CHECK(fixture::sleep_calls() == 1);
}

// #4174: the EOS 70D answered every event poll of a bulb hold with GP_ERROR_IO_USB_FIND after its cable was pulled.
TEST_CASE("GPhoto SDK wrapper reports a camera gone from the USB bus from the event poll of a hold",
          "[gphoto][c-api]") {
    using namespace std::chrono_literals;
    fixture::reset({{"Fake Nikon", "usb:001,002", "Nikon summary"}});
    auto& device = fixture::device("usb:001,002");
    auto& wrapper = GPhotoSDKWrapper::instance();
    const int handle = wrapper.open_camera("Fake Nikon", "usb:001,002");
    const CloseCamera close_at_exit{wrapper, handle};

    fixture::intercept_sleep();
    device.events.push_back({GP_EVENT_UNKNOWN, true, GP_ERROR_IO_USB_FIND});
    CHECK_THROWS_AS(wrapper.drain_events(handle, 1h), alpacacore::vendor::gphoto::GPhotoDeviceGoneException);
    CHECK(fixture::sleep_calls() == 0);
}

TEST_CASE("GPhoto SDK wrapper retries context creation and releases live cameras at process exit", "[gphoto][c-api]") {
    using Catch::Matchers::ContainsSubstring;
    constexpr const char* child_mode = "ALPACABRIDGE_TEST_GPHOTO_EXIT_CHILD";
    if (std::getenv(child_mode) != nullptr) {
        fixture::reset({{"Fake Nikon", "usb:001,002", "Nikon summary"}});
        fixture::fail_next(fixture::Call::ContextNew, GP_ERROR_NO_MEMORY);
        CHECK_THROWS_WITH(GPhotoSDKWrapper::instance(), ContainsSubstring("Failed to create libgphoto2 context"));
        REQUIRE(fixture::resources().contexts == 0);
        REQUIRE(std::atexit([] {
                    const auto counts = fixture::resources();
                    if (counts.cameras != 0 || counts.initialized_cameras != 0 || counts.contexts != 0) {
                        std::_Exit(EXIT_FAILURE);
                    }
                }) == 0);
        auto& wrapper = GPhotoSDKWrapper::instance();
        const int handle = wrapper.open_camera("Fake Nikon", "usb:001,002");
        CHECK(wrapper.get_camera_summary(handle) == "Nikon summary");
        return;
    }

    // Starting a fresh executable isolates the initial failure from the other singleton tests.
    char program[] = "/proc/self/exe";
    char name[] = "GPhoto SDK wrapper retries context creation and releases live cameras at process exit";
    char option[] = "--reporter";
    char reporter[] = "compact";
    std::array<char*, 5> arguments{program, name, option, reporter, nullptr};
    REQUIRE(::setenv(child_mode, "1", 1) == 0);
    pid_t child = 0;
    const int spawn_result = ::posix_spawn(&child, program, nullptr, nullptr, arguments.data(), environ);
    REQUIRE(::unsetenv(child_mode) == 0);
    REQUIRE(spawn_result == 0);
    int status = 0;
    pid_t reaped;
    do {
        reaped = ::waitpid(child, &status, 0);
    } while (reaped == -1 && errno == EINTR);
    REQUIRE(reaped == child);
    REQUIRE(WIFEXITED(status));
    const int exit_code = WEXITSTATUS(status);
    CHECK(exit_code == EXIT_SUCCESS);
}

// Mutation-testing gaps (#2959).
TEST_CASE("GPhoto SDK wrapper lists no camera on an empty bus", "[gphoto][c-api]") {
    fixture::reset({});
    CHECK(GPhotoSDKWrapper::instance().enumerate_cameras().empty());
    CHECK(fixture::resources().detection_lists == 0);
}

TEST_CASE("GPhoto SDK wrapper names the failed stage of an open", "[gphoto][c-api]") {
    using Catch::Matchers::ContainsSubstring;
    fixture::reset({{"Fake Nikon", "usb:001,002", "Nikon summary"}});
    auto& wrapper = GPhotoSDKWrapper::instance();
    const std::pair<fixture::Call, const char*> stages[] = {
        {fixture::Call::CameraNew, "gp_camera_new failed"},
        {fixture::Call::AbilitiesNew, "gp_abilities_list_new failed"},
        {fixture::Call::AbilitiesLoad, "gp_abilities_list_load failed"},
        {fixture::Call::GetAbilities, "gp_abilities_list_get_abilities failed"},
        {fixture::Call::SetAbilities, "gp_camera_set_abilities failed"},
        {fixture::Call::PortListNew, "gp_port_info_list_new failed"},
        {fixture::Call::PortListLoad, "gp_port_info_list_load failed"},
        {fixture::Call::GetPortInfo, "gp_port_info_list_get_info failed"},
        {fixture::Call::SetPortInfo, "gp_camera_set_port_info failed"},
        {fixture::Call::CameraInit, "gp_camera_init failed"},
    };
    for (const auto& [stage, text] : stages) {
        CAPTURE(text);
        fixture::fail_next(stage, GP_ERROR);
        CHECK_THROWS_WITH(wrapper.open_camera("Fake Nikon", "usb:001,002"), ContainsSubstring(text));
    }
}

TEST_CASE("GPhoto SDK wrapper returns every choice of a long list", "[gphoto][c-api]") {
    fixture::reset({{"Fake Nikon", "usb:001,002", "Nikon summary"}});
    std::vector<std::optional<std::string>> choices;
    std::vector<std::string> expected;
    for (int i = 0; i < 50; ++i) {  // longer than the 42 a mutant cut it to; Nikon shutter lists are this long
        choices.emplace_back(std::to_string(i));
        expected.push_back(std::to_string(i));
    }
    fixture::device("usb:001,002").widgets["shutterspeed2"] =
        fixture::Widget{GP_WIDGET_MENU, std::optional<std::string>{"0"}, choices};
    auto& wrapper = GPhotoSDKWrapper::instance();
    const int handle = wrapper.open_camera("Fake Nikon", "usb:001,002");
    const CloseCamera close_at_exit{wrapper, handle};

    CHECK(wrapper.get_choices(handle, "shutterspeed2") == expected);
}

TEST_CASE("GPhoto SDK wrapper logs a failed delete of a captured or stale file, and only then", "[gphoto][c-api]") {
    using namespace std::chrono_literals;
    fixture::reset({{"Fake Nikon", "usb:001,002", "Nikon summary"}});
    auto& device = fixture::device("usb:001,002");
    auto& wrapper = GPhotoSDKWrapper::instance();
    const int handle = wrapper.open_camera("Fake Nikon", "usb:001,002");
    const CloseCamera close_at_exit{wrapper, handle};
    std::vector<std::string> debug;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Debug,
                                       [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                           if (level == alpacacore::logging::LogLevel::Debug)
                                               debug.emplace_back(message);
                                       });
    const auto logged = [&](const std::string& text) {
        return std::count_if(debug.begin(), debug.end(),
                             [&](const std::string& m) { return m.find(text) != std::string::npos; });
    };

    (void)wrapper.capture_and_download(handle);
    CHECK(logged("Failed to delete captured file") == 0);
    fixture::fail_next(fixture::Call::FileDelete, GP_ERROR);
    (void)wrapper.capture_and_download(handle);
    CHECK(logged("Failed to delete captured file") == 1);

    REQUIRE(device.image.present);  // the failed delete left it on the card
    device.events.push_back({GP_EVENT_FILE_ADDED, true});
    wrapper.drain_events(handle, 0ms);
    CHECK(logged("Failed to delete stale file") == 0);
    device.image.present = true;
    device.events.push_back({GP_EVENT_FILE_ADDED, true});
    fixture::fail_next(fixture::Call::FileDelete, GP_ERROR);
    wrapper.drain_events(handle, 0ms);
    CHECK(logged("Failed to delete stale file") == 1);
}
