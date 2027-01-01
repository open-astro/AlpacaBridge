// AlpacaHTTP
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaHTTP.
//
// AlpacaHTTP is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

// The router's management handlers, its common device members and its error
// paths, each through Router::route() (issue #2897). The WiFi handler runs on the
// fake NetworkManager bus (fake_nm_bus.cpp is linked in, so the host's system bus
// is never reached), and the host name and zlib calls go through --wrap seams
// below. Own working directory: a Router reads config/ relative to the cwd.

#include <alpacacore/alpaca_defs.h>
#include <alpacacore/alpacadriver.h>
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/device_registry.h>
#include <alpacacore/util/logging.h>
#include <alpacahttp/config.h>
#include <alpacahttp/request.h>
#include <alpacahttp/router.h>
#include <alpacahttp/software_update.h>
#include <alpacahttp/util/host_timezone.h>
#include <alpacahttp/util/logging_adapter.h>
#include <unistd.h>
#include <zlib.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <iostream>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "fake_nm_bus.h"
#include "fake_usb_serial_tree.h"
#include "route_table_stubs.h"
#include "test_assert.h"

namespace fs = std::filesystem;
using alpacacore::DeviceType;
using alpacacore::logging::LogLevel;

// --wrap seams (CMakeLists.txt): the router's gethostname() and zlib calls.
namespace {
bool g_hostname_fails = false;  // gethostname writes a truncated name and fails, as on ENAMETOOLONG
bool g_deflate_init_fails = false;
bool g_deflate_fails = false;
}  // namespace

extern "C" {
int __real_gethostname(char* name, size_t len);
int __wrap_gethostname(char* name, size_t len) {
    if (g_hostname_fails) {
        std::strncpy(name, "truncated", len);
        errno = ENAMETOOLONG;
        return -1;
    }
    return __real_gethostname(name, len);
}
int __real_deflateInit2_(z_streamp strm, int level, int method, int window_bits, int mem_level, int strategy,
                         const char* version, int stream_size);
int __wrap_deflateInit2_(z_streamp strm, int level, int method, int window_bits, int mem_level, int strategy,
                         const char* version, int stream_size) {
    if (g_deflate_init_fails) return Z_MEM_ERROR;
    return __real_deflateInit2_(strm, level, method, window_bits, mem_level, strategy, version, stream_size);
}
int __real_deflate(z_streamp strm, int flush);
int __wrap_deflate(z_streamp strm, int flush) {
    if (g_deflate_fails) return Z_STREAM_ERROR;
    return __real_deflate(strm, flush);
}
}

namespace {

alpacahttp::Response route(alpacahttp::Router& router, const std::string& method, const std::string& path,
                           const std::string& body = "", const std::string& headers = "") {
    alpacahttp::Request request;
    std::ostringstream raw;
    raw << method << ' ' << path << " HTTP/1.1\r\nHost: localhost\r\n" << headers;
    if (method != "GET") raw << "Content-Length: " << body.size() << "\r\n";
    raw << "\r\n" << body;
    EXPECT(request.parse(raw.str()));
    return router.route(request, 1);
}

nlohmann::json json_of(const alpacahttp::Response& response) {
    return nlohmann::json::parse(response.body(), nullptr, false);
}

int error_number(const alpacahttp::Response& response) { return json_of(response).value("ErrorNumber", -1); }

std::string error_message(const alpacahttp::Response& response) {
    return json_of(response).value("ErrorMessage", std::string());
}

std::string read_text(const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

// A fresh directory under the test's own working directory, entered for the case.
struct ScratchCwd {
    fs::path original = fs::current_path();
    fs::path dir;
    explicit ScratchCwd(const std::string& name) : dir(original / "scratch" / name) {
        std::error_code ec;
        fs::permissions(dir / "config", fs::perms::owner_all, ec);
        fs::remove_all(dir, ec);
        fs::create_directories(dir / "config");
        fs::current_path(dir);
    }
    ~ScratchCwd() {
        std::error_code ec;
        fs::current_path(original, ec);
        fs::permissions(dir / "config", fs::perms::owner_all, ec);
        fs::remove_all(dir, ec);
    }
    ScratchCwd(const ScratchCwd&) = delete;
    ScratchCwd& operator=(const ScratchCwd&) = delete;
};

// Captures every log line for one case and throws std::runtime_error from the
// first line that starts with each of `throw_on`, on the thread that logs it.
// The sink and level before it are restored.
class CaseSink {
public:
    explicit CaseSink(std::vector<std::string> throw_on = {}) : throw_on_(std::move(throw_on)) {
        alpacacore::logging::set_log_level(LogLevel::Trace);
        alpacacore::logging::set_log_sink([this](LogLevel level, std::string_view, std::string_view message) {
            const std::string text(message);
            bool hit = false;
            std::function<void()> hook;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                lines_.emplace_back(level, text);
                if (hook_ && text.rfind(hook_prefix_, 0) == 0) hook = std::exchange(hook_, nullptr);
                for (auto it = throw_on_.begin(); it != throw_on_.end() && !hit; ++it) {
                    if (text.rfind(*it, 0) == 0) {
                        hit = true;
                        throw_on_.erase(it);  // once per prefix
                        break;
                    }
                }
            }
            if (hook) hook();
            if (hit) throw std::runtime_error("test sink refused: " + text.substr(0, 40));
        });
    }
    ~CaseSink() {
        alpacacore::logging::set_log_sink(sink_);
        alpacacore::logging::set_log_level(level_);
    }
    CaseSink(const CaseSink&) = delete;
    CaseSink& operator=(const CaseSink&) = delete;

    // Runs `hook` once, on the thread that logs the next line that starts with `prefix`.
    void on_line(std::string prefix, std::function<void()> hook) {
        std::lock_guard<std::mutex> lock(mutex_);
        hook_prefix_ = std::move(prefix);
        hook_ = std::move(hook);
    }
    // The level of the first line that starts with `prefix`, if one was logged.
    std::optional<LogLevel> level_of(std::string_view prefix) const {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& [level, text] : lines_) {
            if (text.rfind(prefix, 0) == 0) return level;
        }
        return std::nullopt;
    }
    bool saw(std::string_view prefix) const { return level_of(prefix).has_value(); }
    // True when any line holds `needle` anywhere (issue #3195: no line may hold a secret).
    bool any_contains(std::string_view needle) const {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& line : lines_) {
            if (line.second.find(needle) != std::string::npos) return true;
        }
        return false;
    }

private:
    LogLevel level_ = alpacacore::logging::get_log_level();
    alpacacore::logging::LogSink sink_ = alpacacore::logging::get_log_sink();
    std::vector<std::string> throw_on_;
    std::string hook_prefix_;
    std::function<void()> hook_;
    mutable std::mutex mutex_;
    std::vector<std::pair<LogLevel, std::string>> lines_;
};

// A driver of any type with failure knobs. It is not the device class its type
// names, so a type-specific route finds no dispatcher for it.
class ProbeDriver : public alpacacore::AlpacaDriver {
public:
    ProbeDriver(DeviceType type, int number) : type_(type), number_(number) {}
    int get_device_number() const override { return number_; }
    std::string get_name() const override {
        if (auto hook = std::exchange(on_name, nullptr)) hook();
        return "Probe";
    }
    DeviceType get_device_type() const override {
        if (type_read_fails) throw std::runtime_error("type read refused");
        return type_;
    }
    std::string fallback_unique_id() const override { return "probe-" + std::to_string(number_); }
    // The registry's capability listing reads the description before the
    // router does, so it fails only past `description_reads_left` reads.
    std::string get_description() const override {
        if (description_reads_left == 0) throw std::runtime_error("description refused");
        if (description_reads_left > 0) --description_reads_left;
        return "probe device";
    }
    std::string get_driver_info() const override { return "probe driver"; }
    std::string get_driver_version() const override { return "0.0.1"; }
    int get_interface_version() const override { return 1; }
    std::optional<std::string> get_device_firmware() const override {
        if (queries_fail) throw std::runtime_error("firmware refused");
        return std::nullopt;
    }
    std::optional<std::string> get_device_sdk_version() const override {
        if (queries_fail) throw std::runtime_error("sdk refused");
        return std::nullopt;
    }
    std::string get_last_connect_error() const override {
        if (queries_fail) throw std::runtime_error("connect error refused");
        return {};
    }
    bool get_connected() const override { return connected_; }
    void set_connected(bool connected) override { connected_ = connected; }
    void connect() override {
        if (connect_error) std::rethrow_exception(connect_error);
        connected_ = true;
    }
    bool get_connecting() const override {
        if (on_connecting) {
            auto hook = std::move(on_connecting);
            on_connecting = nullptr;
            hook();
        }
        return false;
    }
    std::vector<std::string> get_supported_actions() const override { return actions; }
    std::string command_blind(std::string_view command, bool raw) override {
        commands.emplace_back("blind:" + std::string(command) + (raw ? ":raw" : ""));
        return {};
    }
    bool command_bool(std::string_view command, bool raw) override {
        commands.emplace_back("bool:" + std::string(command) + (raw ? ":raw" : ""));
        return true;
    }
    std::string command_string(std::string_view command, bool raw) override {
        commands.emplace_back("string:" + std::string(command) + (raw ? ":raw" : ""));
        return "reply";
    }
    void adopt_legacy_state() override {
        if (state_moves_fail) throw std::runtime_error("legacy state refused");
    }
    void apply_power_on_state(bool) override {
        if (state_moves_fail) throw std::runtime_error("power-on state refused");
    }

    bool type_read_fails = false;
    bool queries_fail = false;                // firmware, SDK version and last connect error
    mutable int description_reads_left = -1;  // -1: never fails
    bool state_moves_fail = false;
    std::exception_ptr connect_error;
    mutable std::function<void()> on_connecting;
    mutable std::function<void()> on_name;  // runs once, at the next name read
    std::vector<std::string> actions;
    std::vector<std::string> commands;

private:
    DeviceType type_;
    int number_;
    bool connected_ = false;
};

class ProbeTelescope : public route_table_stubs::TelescopeStub {
public:
    using TelescopeStub::TelescopeStub;
    void set_aperture_diameter(double) override {
        if (aperture_fails) throw std::runtime_error("aperture refused");
    }
    std::vector<std::string> get_supported_actions() const override { return actions; }
    void set_site_latitude(double) override {
        if (on_site) on_site();
    }
    bool get_connecting() const override {
        if (auto hook = std::exchange(on_connecting, nullptr)) hook();
        return false;
    }
    bool aperture_fails = false;
    std::vector<std::string> actions;
    std::function<void()> on_site;
    mutable std::function<void()> on_connecting;  // runs once
};

struct Registered {
    std::shared_ptr<alpacacore::AlpacaDriver> device;
    explicit Registered(std::shared_ptr<alpacacore::AlpacaDriver> d) : device(std::move(d)) {
        EXPECT(alpacacore::management::DeviceRegistry::instance().register_device(device));
    }
    ~Registered() {
        alpacacore::management::DeviceRegistry::instance().unregister_device(device->get_device_type(),
                                                                             device->get_device_number());
    }
    Registered(const Registered&) = delete;
    Registered& operator=(const Registered&) = delete;
};

void unregister(DeviceType type, int number) {
    alpacacore::management::DeviceRegistry::instance().unregister_device(type, number);
}

// One catalog entry ("uuu" focuser or telescope) whose factory builds a probe.
namespace catalog = alpacacore::catalog;
const catalog::Field<std::int64_t> kCount{.key = "count", .default_value = 1};
const catalog::Field<std::string> kPortPath{.key = "portPath", .default_value = "", .role = catalog::Role::PortPath};
const catalog::Field<std::int64_t> kUnit{
    .key = "unitIndex", .default_value = 0, .role = catalog::Role::EnumerationIndex, .min = 0};
const catalog::Field<double> kLatitude{.key = "siteLatitude", .default_value = 0.0};
const std::vector<catalog::FieldRef>& uuu_fields() {
    static const std::vector<catalog::FieldRef> fields{kCount.ref(), kPortPath.ref(), kUnit.ref(), kLatitude.ref()};
    return fields;
}
catalog::Schema uuu_schema(DeviceType type) {
    catalog::Schema schema;
    schema.key = {"uuu", type};
    schema.display_name = "Uuu Probe";
    schema.build_option = "ALPACACORE_ENABLE_UUU";
    schema.fields = uuu_fields();
    schema.forget_dropped_selectors = true;
    return schema;
}

// The server of the device edit cases (issues #4021, #4033): a "uuu" catalog in a directory of
// its own, with a hook in the next registration and one in the destructor of every focuser.
struct EditRig {
    struct Hooks {
        std::function<void()> on_bind;  // runs once, before the driver is built; a throw refuses the config
        std::function<void()> on_destroyed;
        // Of the last registration: what its driver calls at a connect that learns config, and its site.
        std::function<void(const catalog::DeviceConfig&)> learned_at_connect;
        std::optional<double> built_latitude;
        std::optional<int> replaces_device_number;
    };
    class Focuser final : public ProbeDriver {
    public:
        Focuser(int number, std::shared_ptr<Hooks> hooks)
            : ProbeDriver(DeviceType::Focuser, number), hooks_(std::move(hooks)) {}
        ~Focuser() override {
            if (auto hook = std::exchange(hooks_->on_destroyed, nullptr)) hook();
        }

    private:
        std::shared_ptr<Hooks> hooks_;
    };

    // `saved` is the stored device list that the server starts with.
    explicit EditRig(const std::string& name, const nlohmann::json& saved = nlohmann::json::array())
        : cwd(name, saved), router([hooks = hooks](catalog::DeviceCatalog& c) {
              for (const DeviceType type : {DeviceType::Focuser, DeviceType::Telescope, DeviceType::Camera}) {
                  c.add(uuu_schema(type));
                  catalog::Factory factory;
                  factory.key = {"uuu", type};
                  factory.bind = [hooks, type](const catalog::DeviceConfig& config, int n,
                                               const catalog::BindContext& context) {
                      if (auto hook = std::exchange(hooks->on_bind, nullptr)) hook();
                      hooks->learned_at_connect = context.learned_at_connect;
                      hooks->built_latitude = config.find(kLatitude);
                      hooks->replaces_device_number = context.replaces_device_number;
                      catalog::BindResult result;
                      if (type == DeviceType::Focuser) {
                          result.driver = std::make_unique<Focuser>(n, hooks);
                      } else if (type == DeviceType::Camera) {
                          result.driver = std::make_unique<route_table_stubs::StalledCameraStub>(n);
                      } else {
                          result.driver = std::make_unique<ProbeTelescope>(n);
                      }
                      return result;
                  };
                  c.add(std::move(factory));
              }
          }) {}
    ~EditRig() { alpacacore::management::DeviceRegistry::instance().clear(); }
    EditRig(const EditRig&) = delete;
    EditRig& operator=(const EditRig&) = delete;

    static std::string device(const std::string& type, int number) {
        return R"({"deviceType":")" + type + R"(","deviceNumber":)" + std::to_string(number) + "}";
    }
    // Body of a configuredevice; `replaced` is the number of the device it replaces.
    static std::string config(const std::string& type, int number, std::optional<int> replaced = std::nullopt) {
        nlohmann::json body = nlohmann::json::parse(device(type, number));
        body["vendor"] = "uuu";
        if (replaced) body["replaces"] = nlohmann::json::parse(device(type, *replaced));
        return body.dump();
    }
    // The same body with the members of `more`.
    static std::string with(const std::string& body, const nlohmann::json& more) {
        nlohmann::json out = nlohmann::json::parse(body);
        out.update(more);
        return out.dump();
    }
    int put_latitude(int number, double value) {
        return error_number(route(router, "PUT", "/api/v1/telescope/" + std::to_string(number) + "/sitelatitude",
                                  "SiteLatitude=" + std::to_string(value)));
    }
    static std::shared_ptr<ProbeTelescope> telescope(int number) {
        return std::dynamic_pointer_cast<ProbeTelescope>(
            alpacacore::management::DeviceRegistry::instance().get_device(DeviceType::Telescope, number));
    }
    static catalog::DeviceConfig learned_port(const std::string& port) {
        catalog::DeviceConfig learned;
        learned.set(kPortPath.key, port);
        return learned;
    }
    int post(const std::string& call, const std::string& body) {
        return error_number(route(router, "POST", "/management/v1/" + call, body));
    }
    // The stored entry of a device, null when there is none.
    static nlohmann::json stored(const std::string& type, int number) {
        for (const auto& entry : nlohmann::json::parse(read_text("config/registered_devices.json"))) {
            if (entry["deviceType"] == type && entry["deviceNumber"] == number) return entry;
        }
        return nullptr;
    }
    // The unique ID of the registered device, empty when there is none. The same device must be the stored one.
    static std::string agreed_id(const std::string& type, int number) {
        const auto kind = type == "focuser" ? DeviceType::Focuser : DeviceType::Telescope;
        const auto running = alpacacore::management::DeviceRegistry::instance().get_device(kind, number);
        const std::string id = running ? running->get_unique_id() : std::string();
        const nlohmann::json entry = stored(type, number);
        EXPECT((entry.is_null() ? std::string() : entry.value("uniqueId", "no ID")) == id);
        return id;
    }

    // One call on another thread.
    class Other {
    public:
        Other(EditRig& rig, std::string call, std::string body)
            : Other([&rig, call = std::move(call), body = std::move(body)] { return rig.post(call, body); }) {}
        explicit Other(std::function<int()> request)
            : thread_([this, request = std::move(request)] {
                  answer_ = request();
                  std::lock_guard<std::mutex> lock(mutex_);
                  done_ = true;
                  changed_.notify_all();
              }) {}
        // True when the call answered within `bound`.
        bool answered(std::chrono::milliseconds bound) {
            std::unique_lock<std::mutex> lock(mutex_);
            return changed_.wait_for(lock, bound, [this] { return done_; });
        }
        int answer() {
            thread_.join();
            return answer_;
        }

    private:
        std::mutex mutex_;
        std::condition_variable changed_;
        bool done_ = false;
        int answer_ = -1;
        std::thread thread_;  // last: it uses the members above
    };

    // Long enough for a call that does not wait to finish; a case that passes always spends it.
    static constexpr std::chrono::milliseconds kMeanwhile{300};
    static constexpr std::chrono::milliseconds kLong{20000};

    struct SavedCwd : ScratchCwd {
        SavedCwd(const std::string& name, const nlohmann::json& saved) : ScratchCwd(name) {
            std::ofstream("config/registered_devices.json") << saved;
        }
    };
    SavedCwd cwd;
    std::shared_ptr<Hooks> hooks = std::make_shared<Hooks>();
    CaseSink sink;
    alpacahttp::Router router;
};

// The registry and the ImageArray request must be the only owners when the edit starts.
void expect_download_ended(alpacahttp::Router& router, const std::string& call, const std::string& body) {
    auto camera = std::make_shared<route_table_stubs::StalledCameraStub>(9712);
    const std::weak_ptr<route_table_stubs::StalledCameraStub> alive = camera;
    EXPECT(alpacacore::management::DeviceRegistry::instance().register_device(camera));
    auto reader =
        std::async(std::launch::async, [&router] { return route(router, "GET", "/api/v1/camera/9712/imagearray"); });
    for (int i = 0; i < 500 && camera->readers.load() == 0; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT(camera->readers.load() == 1);
    camera.reset();
    const auto began = std::chrono::steady_clock::now();
    EXPECT(error_number(route(router, "POST", "/management/v1/" + call, body)) == 0);
    const auto answer = reader.get();  // bounded by StalledCameraStub::kStallLimit
    EXPECT(std::chrono::steady_clock::now() - began < std::chrono::seconds(4));
    EXPECT(answer.status_code() == 200);
    EXPECT(error_number(answer) == alpacacore::AlpacaError::InvalidOperation);
    EXPECT(error_message(answer) == "ended");
    EXPECT(alive.expired());
}

std::string today_log_name() { return alpacahttp::util::current_log_filename(); }

}  // namespace

int main() {
    std::cout << "Testing router management handlers...\n";

    {
        // case: GET loglevel names the Debug and Error levels
        const CaseSink sink;
        alpacahttp::Router router;
        alpacacore::logging::set_log_level(LogLevel::Debug);
        EXPECT(json_of(route(router, "GET", "/management/v1/loglevel"))["Value"]["Level"] == "DEBUG");
        alpacacore::logging::set_log_level(LogLevel::Error);
        EXPECT(json_of(route(router, "GET", "/management/v1/loglevel"))["Value"]["Level"] == "ERROR");
    }

    {
        // case: PUT loglevel refuses a body that is not JSON and one without a level
        const ScratchCwd cwd("loglevel-refusals");
        const CaseSink sink;
        alpacahttp::Router router;
        const auto not_json = route(router, "PUT", "/management/v1/loglevel", "level=DEBUG");
        EXPECT(error_number(not_json) == 0x401 && error_message(not_json) == "Invalid JSON payload");
        const auto no_level = route(router, "PUT", "/management/v1/loglevel", R"({"Lvl":"DEBUG"})");
        EXPECT(error_number(no_level) == 0x402 && error_message(no_level) == "Request must include a 'level' property");
    }

    {
        // case: PUT loglevel applies a level whose save throws and warns
        // The save logs its own failure; a throw from that line is a save that throws.
        const ScratchCwd cwd("loglevel-unsaved");
        fs::remove_all("config");
        std::ofstream("config") << "a file where the directory should be";
        const CaseSink sink({"Failed to persist log level: "});
        alpacahttp::Router router;
        const auto response = route(router, "PUT", "/management/v1/loglevel", R"({"level":"WARNING"})");
        EXPECT(error_number(response) == 0);
        EXPECT(alpacacore::logging::get_log_level() == LogLevel::Warn);
        EXPECT(sink.level_of("Failed to persist log level: test sink refused") == LogLevel::Warn);
        fs::remove("config");
    }

    {
        // case: PUT loglevel answers a failure after the level is set with the failure envelope
        const ScratchCwd cwd("loglevel-failure");
        const CaseSink sink({"Log level set to"});
        alpacahttp::Router router;
        const auto response =
            route(router, "PUT", "/management/v1/loglevel?ClientTransactionID=5", R"({"level":"INFO"})");
        EXPECT(error_number(response) == 0x500);
        EXPECT(error_message(response).rfind("Failed to update log level: test sink refused", 0) == 0);
        EXPECT(json_of(response).value("ClientTransactionID", 0) == 5);
    }

    {
        // case: a description write escapes quotes, backslashes and control characters in the config file
        const ScratchCwd cwd("description-escape");
        std::ofstream("config.yaml") << "server:\n  name: \"x\"\n";
        alpacahttp::Router router;
        router.set_config_path((cwd.dir / "config.yaml").string());
        const nlohmann::json body{{"Location", std::string("a\\b\"c\nd\re\tf\x01g")}, {"ClientTransactionID", 77}};
        const auto response = route(router, "PUT", "/management/v1/description", body.dump());
        EXPECT(error_number(response) == 0);
        EXPECT(json_of(response).value("ClientTransactionID", 0) == 77);
        EXPECT(read_text("config.yaml").find(R"(location: "a\\b\"c\nd\re\tfg")") != std::string::npos);
        alpacahttp::Config reread;
        EXPECT(reread.load("config.yaml"));
        EXPECT(reread.location() == "a\\b\"c\nd\re\tfg");
    }

    {
        // case: a description write that fails after its checks is a DriverError logged at ERROR
        const ScratchCwd cwd("description-failure");
        const CaseSink sink({"syncSystemClockFromClients"});
        alpacahttp::Router router;
        const auto response =
            route(router, "PUT", "/management/v1/description", R"({"SyncSystemClockFromClients":true})");
        EXPECT(response.status_code() == 200);
        EXPECT(error_number(response) == 0x500);
        EXPECT(sink.level_of("Error writing description: ") == LogLevel::Error);
    }

    {
        // case: AllowedHosts refuses an entry with no label and one longer than 253 characters
        const ScratchCwd cwd("allowed-hosts");
        alpacahttp::Router router;
        // Five labels of 50 characters and four dots: 254 characters.
        std::string long_name = std::string(50, 'a');
        for (int label = 1; label < 5; ++label) long_name += "." + std::string(50, 'a');
        EXPECT(long_name.size() == 254);
        for (const std::string& entry : {std::string("."), long_name}) {
            const nlohmann::json body{{"AllowedHosts", entry}};
            const auto response = route(router, "PUT", "/management/v1/description", body.dump());
            EXPECT(response.status_code() == 400);
            EXPECT(error_number(response) == 0x401);
        }
        const nlohmann::json longest{{"AllowedHosts", long_name.substr(1)}};
        EXPECT(error_number(route(router, "PUT", "/management/v1/description", longest.dump())) == 0);
    }

    {
        // case: a host name that cannot be read whole is not trusted by the Host check
        const ScratchCwd cwd("hostname-failure");
        g_hostname_fails = true;
        alpacahttp::Router router;
        g_hostname_fails = false;
        router.set_host_check_enabled(true);
        EXPECT(route(router, "GET", "/management/v1/apiversions").status_code() == 200);  // localhost passes
        alpacahttp::Request request;
        EXPECT(request.parse("GET /management/v1/apiversions HTTP/1.1\r\nHost: truncated\r\n\r\n"));
        EXPECT(router.route(request, 1).status_code() == 403);
    }

    {
        // case: a deeply nested request body is refused on every path that reads JSON
        auto telescope = std::make_shared<route_table_stubs::TelescopeStub>(9721);
        telescope->set_connected(true);
        const Registered registered(telescope);
        alpacahttp::Router router;
        const std::string deep = std::string(30000, '[') + std::string(30000, ']');
        const std::string body = R"({"Action":"x","Parameters":)" + deep + R"(,"vendor":"x","deviceType":"telescope"})";
        const auto action = route(router, "PUT", "/api/v1/telescope/9721/action", body);
        EXPECT(action.status_code() == 400);  // nothing readable, so no Action
        for (const char* path : {"configuredevice", "removedevice"}) {
            const auto refused = route(router, "POST", std::string("/management/v1/") + path, body);
            EXPECT(error_message(refused) == "Invalid JSON: nested deeper than 64 levels");
        }
        const auto updated = route(router, "POST", "/management/v1/updatedevice", body);
        EXPECT(error_message(updated) == "Invalid JSON body: expected an object");
    }

    {
        // case: a moveaxislease value with surrounding spaces is read as its number
        auto telescope = std::make_shared<route_table_stubs::TelescopeStub>(9701);
        telescope->set_connected(true);
        const Registered registered(telescope);
        alpacahttp::Router router;
        const auto read =
            route(router, "PUT", "/api/v1/telescope/9701/action", "Action=moveaxislease&Parameters=%20%20");
        EXPECT(error_number(read) == 0 && json_of(read).value("Value", "") == "0");
        const auto cleared =
            route(router, "PUT", "/api/v1/telescope/9701/action", "Action=moveaxislease&Parameters=%200%20");
        EXPECT(error_number(cleared) == 0 && json_of(cleared).value("Value", "") == "0");
    }

    {
        // case: leases of clients that went stale make room in a full moveaxislease book
        auto telescope = std::make_shared<route_table_stubs::TelescopeStub>(9720);
        telescope->set_connected(true);
        const Registered registered(telescope);
        alpacahttp::Router router;
        const std::string base = "/api/v1/telescope/9720/";
        const auto lease = [&](int client) {
            const std::string id = "&ClientID=" + std::to_string(client);
            EXPECT(error_number(route(router, "PUT", base + "connected", "Connected=true" + id)) == 0);
            return route(router, "PUT", base + "action", "Action=moveaxislease&Parameters=30" + id);
        };
        EXPECT(error_number(lease(1)) == 0);
        // 255 clients that set a lease and were never heard from again.
        for (int gone = 0; gone < 255; ++gone) {
            EXPECT(telescope->move_axis_leases().set_lease("8#10.0.0.9#" + std::to_string(gone), 30));
        }
        EXPECT(json_of(lease(1000)).value("Value", "") == "30");
        const auto held = telescope->move_axis_leases().leased_clients();
        EXPECT(held == std::vector<std::string>({"0##1", "0##1000"}));
    }

    {
        // case: a device whose type names a class it is not gets NotImplemented and is skipped by the watchdog
        const Registered registered(std::make_shared<ProbeDriver>(DeviceType::Telescope, 9702));
        alpacahttp::Router router;
        router.set_motion_watchdog_interval(std::chrono::seconds(1));
        router.run_motion_watchdogs(std::chrono::steady_clock::now());
        const auto response = route(router, "GET", "/api/v1/telescope/9702/altitude");
        EXPECT(response.status_code() == 200 && error_number(response) == 0x400);
        EXPECT(error_message(response) == "Method 'altitude' not yet implemented for device type Telescope");
    }

    {
        // case: an unknown path echoes the query ClientTransactionID in its 404
        alpacahttp::Router router;
        const auto response = route(router, "GET", "/nothing/here?ClientTransactionID=31");
        EXPECT(response.status_code() == 404);
        EXPECT(json_of(response).value("ClientTransactionID", 0) == 31);
    }

    {
        // case: a handler failure that escapes its handler is answered as an internal error
        const CaseSink sink({"Handling setup endpoint"});
        alpacahttp::Router router;
        const auto response = route(router, "GET", "/setup/v1/focuser/0/setup");
        EXPECT(response.status_code() == 200 && error_number(response) == 0x500);
        EXPECT(error_message(response).rfind("Internal server error: test sink refused", 0) == 0);
        EXPECT(sink.level_of("Router error: ") == LogLevel::Error);
    }

    {
        // case: a setup page request for a device answers the stub page
        alpacahttp::Router router;
        const auto response = route(router, "GET", "/setup/v1/telescope/3/setup");
        EXPECT(response.status_code() == 200);
        EXPECT(response.get_header("Content-Type") == "text/html");
        EXPECT(response.body().find("does not expose a custom setup page") != std::string::npos);
    }

    {
        // case: a device method on a verb the parser does not know names it UNKNOWN in the 400
        const Registered registered(std::make_shared<ProbeDriver>(DeviceType::Focuser, 9703));
        alpacahttp::Router router;
        const auto response = route(router, "PATCH", "/api/v1/focuser/9703/connected", "Connected=true");
        EXPECT(response.status_code() == 400);
        EXPECT(response.body() == "Method 'connected' does not accept UNKNOWN");
    }

    {
        // case: a device failure outside the device call is a DriverError logged at ERROR
        const CaseSink sink;
        auto probe = std::make_shared<ProbeDriver>(DeviceType::Focuser, 9704);
        const Registered registered(probe);
        probe->type_read_fails = true;
        alpacahttp::Router router;
        const auto response = route(router, "PUT", "/api/v1/focuser/9704/connected", "Connected=true");
        probe->type_read_fails = false;
        EXPECT(response.status_code() == 200 && error_number(response) == 0x500);
        EXPECT(error_message(response) == "type read refused");
        EXPECT(sink.level_of("Device error: ") == LogLevel::Error);
    }

    {
        // case: Connected=true and Connect refuse a device removed while they wait for it
        auto probe = std::make_shared<ProbeDriver>(DeviceType::Focuser, 9705);
        alpacahttp::Router router;
        for (const std::string member : {"connected", "connect"}) {
            const Registered registered(probe);
            probe->on_connecting = [] { unregister(DeviceType::Focuser, 9705); };
            const auto response = route(router, "PUT", "/api/v1/focuser/9705/" + member, "Connected=true&ClientID=3");
            EXPECT(error_number(response) == 0x40B && error_message(response) == "Device has been removed");
            EXPECT(!probe->get_connected());
        }
    }

    {
        // case: removing a camera ends its stalled image download, so the request lets the driver go (#3924)
        alpacahttp::Router router;
        expect_download_ended(router, "removedevice", EditRig::device("camera", 9712));
    }

    {
        // case: an edit cannot replace a camera while its first connection can still learn a serial
        EditRig rig("connecting-camera");
        struct ConnectingCamera final : route_table_stubs::CameraStub {
            using CameraStub::CameraStub;
            bool get_connecting() const override {
                if (auto complete = std::exchange(finish, nullptr)) complete();
                return connecting;
            }
            mutable std::function<void()> finish;
            bool connecting = true;
        };
        ConnectingCamera* camera = nullptr;
        catalog::Factory factory;
        factory.key = {"uuu", DeviceType::Camera};
        factory.bind = [&](const catalog::DeviceConfig&, int n, const catalog::BindContext& context) {
            rig.hooks->learned_at_connect = context.learned_at_connect;
            catalog::BindResult result;
            auto device = std::make_unique<ConnectingCamera>(n);
            camera = device.get();
            result.driver = std::move(device);
            return result;
        };
        rig.router.catalog().add(std::move(factory));
        EXPECT(rig.post("configuredevice", EditRig::config("camera", 9712)) == 0);
        auto edit = nlohmann::json::parse(EditRig::config("camera", 9712, 9712));
        edit["replaces"]["serialNumber"] = "";
        EXPECT(rig.post("configuredevice", edit.dump()) == alpacacore::AlpacaError::InvalidOperation);
        const auto original = alpacacore::management::DeviceRegistry::instance().get_device(DeviceType::Camera, 9712);
        EXPECT(original.get() == camera);
        // A disconnect in progress can still report Connected until close completes.
        camera->set_connected(true);
        EXPECT(rig.post("configuredevice", edit.dump()) == alpacacore::AlpacaError::InvalidOperation);
        EXPECT(alpacacore::management::DeviceRegistry::instance().get_device(DeviceType::Camera, 9712) == original);
        camera->set_connected(false);
        camera->connecting = false;
        edit["replaces"]["vendor"] = "uuu";
        edit["replaces"]["unitIndex"] = 1;
        EXPECT(rig.post("configuredevice", edit.dump()) == alpacacore::AlpacaError::InvalidOperation);
        edit["replaces"]["unitIndex"] = 0;
        camera->finish = [&] {
            catalog::DeviceConfig learned;
            learned.set("serialNumber", std::string("SV-17"));
            rig.hooks->learned_at_connect(learned);
            camera->connecting = false;
        };
        EXPECT(rig.post("configuredevice", edit.dump()) == alpacacore::AlpacaError::InvalidOperation);
        EXPECT(alpacacore::management::DeviceRegistry::instance().get_device(DeviceType::Camera, 9712) == original);
        EXPECT(EditRig::stored("camera", 9712).value("serialNumber", "") == "SV-17");
        edit["replaces"]["serialNumber"] = "SV-17";
        edit["unitIndex"] = 0;
        EXPECT(rig.post("configuredevice", edit.dump()) == 0);
    }

    {
        // case: replacing a camera ends its stalled image download and releases the old driver (#4170)
        EditRig rig("replace-camera");
        expect_download_ended(rig.router, "configuredevice", EditRig::config("camera", 9712, 9712));
        const auto replacement = std::dynamic_pointer_cast<route_table_stubs::StalledCameraStub>(
            alpacacore::management::DeviceRegistry::instance().get_device(DeviceType::Camera, 9712));
        EXPECT(replacement && replacement->downloads_allowed());
    }

    {
        // case: a refused edit leaves downloads enabled on the restored camera (#4170)
        EditRig rig("refused-camera-edit");
        auto camera = std::make_shared<route_table_stubs::StalledCameraStub>(9712);
        const Registered registered(camera);
        rig.hooks->on_bind = [] { throw std::runtime_error("factory refused"); };
        EXPECT(rig.post("configuredevice", EditRig::config("camera", 9712, 9712)) != 0);
        EXPECT(!rig.hooks->on_bind);  // registration reached the refusing factory
        EXPECT(alpacacore::management::DeviceRegistry::instance().get_device(DeviceType::Camera, 9712) == camera);
        EXPECT(camera->downloads_allowed());
    }

    {
        // case: a connect that throws keeps its error and drops the caller's registration
        auto probe = std::make_shared<ProbeDriver>(DeviceType::Focuser, 9706);
        const Registered registered(probe);
        alpacahttp::Router router;
        const auto active = [&] {
            const auto listing = json_of(route(router, "GET", "/management/v1/configureddevices"));
            for (const auto& device : listing["Value"]) {
                if (device.value("DeviceNumber", -1) == 9706 && device.value("DeviceType", "") == "Focuser") {
                    return device.value("ActiveClients", -1);
                }
            }
            return -1;
        };
        const std::string web_ui = "X-AlpacaBridge-Client: web-ui\r\n";
        probe->connect_error =
            std::make_exception_ptr(alpacacore::AlpacaException("busy", alpacacore::AlpacaError::InvalidOperation));
        auto response = route(router, "PUT", "/api/v1/focuser/9706/connected", "Connected=true&ClientID=4", web_ui);
        EXPECT(error_number(response) == 0x40B && error_message(response) == "busy");
        EXPECT(active() == 0);
        probe->connect_error = std::make_exception_ptr(std::runtime_error("port vanished"));
        response = route(router, "PUT", "/api/v1/focuser/9706/connected", "Connected=true&ClientID=4", web_ui);
        EXPECT(error_number(response) == 0x500 && error_message(response) == "port vanished");
        EXPECT(active() == 0);
    }

    {
        // case: SupportedActions passes the driver's actions and lists moveaxislease once
        auto telescope = std::make_shared<ProbeTelescope>(9707);
        telescope->set_connected(true);
        telescope->actions = {"Park", "MoveAxisLease"};
        const Registered registered(telescope);
        auto probe = std::make_shared<ProbeDriver>(DeviceType::Focuser, 9707);
        probe->actions = {"Alpha", "Beta"};
        const Registered registered_probe(probe);
        alpacahttp::Router router;
        EXPECT(json_of(route(router, "GET", "/api/v1/telescope/9707/supportedactions"))["Value"] ==
               nlohmann::json::array({"Park", "MoveAxisLease"}));
        EXPECT(json_of(route(router, "GET", "/api/v1/focuser/9707/supportedactions"))["Value"] ==
               nlohmann::json::array({"Alpha", "Beta"}));
    }

    {
        // case: Action and Command members read JSON bodies, refuse wrong JSON types and read a form Raw
        auto probe = std::make_shared<ProbeDriver>(DeviceType::Focuser, 9708);
        const Registered registered(probe);
        alpacahttp::Router router;
        const std::string base = "/api/v1/focuser/9708/";
        EXPECT(route(router, "PUT", base + "action", R"({"Action":5})").status_code() == 400);
        for (const std::string member : {"commandblind", "commandbool", "commandstring"}) {
            EXPECT(route(router, "PUT", base + member, R"({"Command":5})").status_code() == 400);
            EXPECT(route(router, "PUT", base + member, R"({"Command":"x","Raw":5})").status_code() == 400);
            EXPECT(error_number(route(router, "PUT", base + member, R"({"Command":"a","Raw":true})")) == 0);
            EXPECT(error_number(route(router, "PUT", base + member, R"({"Command":"b","Raw":"false"})")) == 0);
            EXPECT(error_number(route(router, "PUT", base + member, "Command=c&Raw=true")) == 0);
        }
        EXPECT((probe->commands == std::vector<std::string>{"blind:a:raw", "blind:b", "blind:c:raw", "bool:a:raw",
                                                            "bool:b", "bool:c:raw", "string:a:raw", "string:b",
                                                            "string:c:raw"}));
    }

    {
        // case: the root and apiversions requests echo the query ClientTransactionID
        alpacahttp::Router router;
        EXPECT(json_of(route(router, "GET", "/api?ClientTransactionID=41")).value("ClientTransactionID", 0) == 41);
        EXPECT(json_of(route(router, "GET", "/management/v1/apiversions?ClientTransactionID=42"))
                   .value("ClientTransactionID", 0) == 42);
    }

    {
        // case: apiversions answers a failure after its reply is built with the error envelope
        const CaseSink sink({"API versions response"});
        alpacahttp::Router router;
        const auto response = route(router, "GET", "/management/v1/apiversions?ClientTransactionID=43");
        EXPECT(error_number(response) == 0x500 && json_of(response).value("ClientTransactionID", 0) == 43);
        EXPECT(sink.level_of("Error getting API versions: ") == LogLevel::Error);
    }

    {
        // case: devicecatalog answers a descriptor it cannot describe with the error envelope
        static const std::vector<catalog::FieldRef> bad_fields = [] {
            catalog::FieldRef field;
            field.key = "names";
            field.kind = catalog::FieldRef::Kind::StringList;
            field.default_value = std::string("not a list");
            return std::vector<catalog::FieldRef>{field};
        }();
        const CaseSink sink;
        alpacahttp::Router router([](catalog::DeviceCatalog& c) {
            catalog::Schema schema = uuu_schema(DeviceType::Focuser);
            schema.fields = bad_fields;
            c.add(std::move(schema));
        });
        const auto response = route(router, "GET", "/management/v1/devicecatalog");
        EXPECT(error_number(response) == 0x500);
        EXPECT(sink.level_of("Error getting device catalog: ") == LogLevel::Error);
        const CaseSink throwing({"Error getting device catalog"});
        EXPECT(error_message(route(router, "GET", "/management/v1/devicecatalog"))
                   .rfind("Internal server error: test sink refused", 0) == 0);
    }

    {
        // case: configureddevices leaves out what a driver fails to report and still lists it
        auto probe = std::make_shared<ProbeDriver>(DeviceType::Focuser, 9709);
        probe->queries_fail = true;
        const Registered registered(probe);
        probe->description_reads_left = 1;  // the registry's read, then the router's fails
        const CaseSink sink;
        alpacahttp::Router router;
        const nlohmann::json* listed = nullptr;
        const auto devices = json_of(route(router, "GET", "/management/v1/configureddevices"))["Value"];
        for (const auto& device : devices) {
            if (device.value("DeviceNumber", -1) == 9709) listed = &device;
        }
        EXPECT(listed != nullptr && !listed->contains("Description") && !listed->contains("LastConnectError"));
        for (const char* line :
             {"Firmware query failed for Probe: firmware refused", "SDK version query failed for Probe: sdk refused",
              "Description query failed for Probe: description refused",
              "Connect-error query failed for Probe: connect error refused"}) {
            EXPECT(sink.level_of(line) == LogLevel::Warn);
        }
    }

    {
        // case: configureddevices still lists a device removed after the listing began, with no live state (#3371)
        auto probe = std::make_shared<ProbeDriver>(DeviceType::Focuser, 9713);
        const Registered registered(probe);
        // The registry reads the name from its own copy of the device list, before the router looks the device up.
        probe->on_name = [] { unregister(DeviceType::Focuser, 9713); };
        alpacahttp::Router router;
        const auto devices = json_of(route(router, "GET", "/management/v1/configureddevices"))["Value"];
        const nlohmann::json* listed = nullptr;
        for (const auto& device : devices) {
            if (device.value("DeviceNumber", -1) == 9713) listed = &device;
        }
        EXPECT(listed != nullptr && listed->value("DeviceName", "") == "Probe");
        EXPECT(listed != nullptr && !listed->contains("Connected") && !listed->contains("ActiveClients"));
    }

    {
        // case: configureddevices and faileddevices answer a listing failure with the error envelope
        auto probe = std::make_shared<ProbeDriver>(DeviceType::Focuser, 9710);
        probe->queries_fail = true;
        const Registered registered(probe);
        const ScratchCwd cwd("listing-failures");
        std::ofstream("config/registered_devices.json")
            << R"([{"vendor":"nope","deviceType":"focuser","deviceNumber":9711}])";
        alpacahttp::Router router;
        {
            const CaseSink sink({"Firmware query failed"});
            const auto response = route(router, "GET", "/management/v1/configureddevices?ClientTransactionID=8");
            EXPECT(error_number(response) == 0x500 && json_of(response).value("ClientTransactionID", 0) == 8);
            EXPECT(sink.level_of("Error getting configured devices: ") == LogLevel::Error);
        }
        {
            // The listing logs nothing, so its failure comes from the error line of an earlier one.
            const CaseSink sink({"Firmware query failed", "Error getting configured devices"});
            const auto response = route(router, "GET", "/management/v1/configureddevices");
            EXPECT(error_message(response).rfind("Internal server error: test sink refused", 0) == 0);
        }
        const auto failed = route(router, "GET", "/management/v1/faileddevices?ClientTransactionID=9");
        EXPECT(json_of(failed).value("ClientTransactionID", 0) == 9);
        EXPECT(json_of(failed)["Value"].size() == 1);
        probe->description_reads_left = 0;  // the registry's capability listing fails
        {
            const CaseSink sink;
            const auto refused = route(router, "GET", "/management/v1/faileddevices?ClientTransactionID=10");
            EXPECT(error_number(refused) == 0x500 && json_of(refused).value("ClientTransactionID", 0) == 10);
            EXPECT(sink.level_of("Error getting failed devices: description refused") == LogLevel::Error);
        }
        {
            const CaseSink sink({"Error getting failed devices"});
            EXPECT(error_message(route(router, "GET", "/management/v1/faileddevices"))
                       .rfind("Internal server error: test sink refused", 0) == 0);
        }
        probe->description_reads_left = -1;
    }

    {
        // case: attacheddevices lists a HID device and skips a configured entry the catalog cannot read
        alpacacore::test::FakeUsbSerialTree tree;
        const ScratchCwd cwd("attached");
        std::ofstream("config/registered_devices.json")
            << R"([{"vendor":"uuu","deviceType":"focuser","deviceNumber":9712,"count":"many"},)"
            << R"({"vendor":"uuu","deviceType":"focuser","deviceNumber":9721,"portPath":"/dev/hidraw7"}])";
        const CaseSink sink;
        alpacahttp::Router router([](catalog::DeviceCatalog& c) {
            c.add(uuu_schema(DeviceType::Focuser));
            c.add_hid_lister({"uuu", DeviceType::Focuser},
                             [] { return std::vector<catalog::AttachedHidDevice>{{"/dev/hidraw7", "Uuu Hid"}}; });
        });
        router.set_attached_device_roots(tree.roots());
        const auto json = json_of(route(router, "GET", "/management/v1/attacheddevices"));
        bool hid = false;
        for (const auto& device : json["Value"]["Devices"]) {
            hid = hid || (device.value("Kind", "") == "hid" && device.value("Port", "") == "/dev/hidraw7" &&
                          device.value("Name", "") == "Uuu Hid" && device.value("Configured", false) &&
                          device["ConfiguredAs"] ==
                              nlohmann::json::array({{{"DeviceType", "Focuser"}, {"DeviceNumber", 9721}}}) &&
                          device["Candidates"][0]["Config"]["portPath"] == "/dev/hidraw7");
        }
        EXPECT(hid);
        EXPECT(sink.level_of("attacheddevices: skipping configured entry uuu focuser 9712: ") == LogLevel::Debug);
    }

    {
        // case: attacheddevices answers a listing failure with the error envelope
        alpacacore::test::FakeUsbSerialTree tree;
        const ScratchCwd cwd("attached-failure");
        const CaseSink sink({"attacheddevices: uuu HID lister failed"});
        alpacahttp::Router router([](catalog::DeviceCatalog& c) {
            c.add(uuu_schema(DeviceType::Focuser));
            c.add_hid_lister({"uuu", DeviceType::Focuser}, []() -> std::vector<catalog::AttachedHidDevice> {
                throw std::runtime_error("hid_init failed");
            });
        });
        router.set_attached_device_roots(tree.roots());
        const auto response = route(router, "GET", "/management/v1/attacheddevices?ClientTransactionID=12");
        EXPECT(error_number(response) == 0x500 && json_of(response).value("ClientTransactionID", 0) == 12);
        EXPECT(sink.level_of("Error listing attached devices: ") == LogLevel::Error);
    }

    {
        // case: web files are served with their content type and never from outside the web root
        const ScratchCwd cwd("static-files");
        fs::create_directories("web");
        for (const char* name : {"a.css", "a.json", "a.svg", "a.png", "a.txt", "plain.html"}) {
            std::ofstream(fs::path("web") / name) << "body of " << name;
        }
        std::ofstream("secret.txt") << "outside";
        fs::create_symlink(cwd.dir / "secret.txt", "web/escape.txt");
        std::ofstream("web/locked.css") << "locked";
        fs::permissions("web/locked.css", fs::perms::none);
        alpacahttp::Router router;
        const std::pair<const char*, const char*> types[] = {{"a.css", "text/css"},
                                                             {"a.json", "application/json"},
                                                             {"a.svg", "image/svg+xml"},
                                                             {"a.png", "image/png"},
                                                             {"a.txt", "text/plain"}};
        for (const auto& [name, type] : types) {
            const auto response = route(router, "GET", std::string("/web/") + name);
            EXPECT(response.status_code() == 200 && response.get_header("Content-Type") == type);
            EXPECT(response.body() == std::string("body of ") + name);
        }
        EXPECT(route(router, "GET", "/web/escape.txt").status_code() == 404);
        EXPECT(route(router, "GET", "/web/locked.css").status_code() == 404);
        EXPECT(route(router, "GET", "/web/" + std::string(300, 'n') + ".css").status_code() == 404);
        fs::permissions("web/locked.css", fs::perms::owner_all);
    }

    {
        // case: configuredevice answers a refusal with no text with its own message
        const ScratchCwd cwd("configure-empty-refusal");
        alpacahttp::Router router([](catalog::DeviceCatalog& c) {
            catalog::Schema schema = uuu_schema(DeviceType::Focuser);
            schema.normalize = [](const catalog::DeviceConfig& config, catalog::Source source) {
                catalog::NormalizeResult result{config, {}, std::nullopt};
                if (source == catalog::Source::Api) result.rejection = std::string();
                return result;
            };
            c.add(std::move(schema));
        });
        const auto response = route(router, "POST", "/management/v1/configuredevice",
                                    R"({"vendor":"uuu","deviceType":"focuser","deviceNumber":9713})");
        EXPECT(error_number(response) == 0x401);
        EXPECT(error_message(response) == "Failed to register device. Please verify the configuration.");
    }

    {
        // case: configuredevice refuses a config without a device number
        const ScratchCwd cwd("configure-no-number");
        alpacahttp::Router router;
        const auto response =
            route(router, "POST", "/management/v1/configuredevice", R"({"vendor":"uuu","deviceType":"focuser"})");
        EXPECT(error_number(response) == 0x401);
        EXPECT(error_message(response) == "Missing required fields: deviceType, vendor, and deviceNumber");
    }

    {
        // case: configuredevice answers a factory failure as a DriverError logged at ERROR
        const ScratchCwd cwd("configure-factory-failure");
        const CaseSink sink;
        alpacahttp::Router router([](catalog::DeviceCatalog& c) {
            c.add(uuu_schema(DeviceType::Focuser));
            c.add(catalog::Factory{{"uuu", DeviceType::Focuser},
                                   [](const catalog::DeviceConfig&, int) -> std::unique_ptr<alpacacore::AlpacaDriver> {
                                       throw std::runtime_error("factory refused");
                                   }});
        });
        const auto response = route(router, "POST", "/management/v1/configuredevice",
                                    R"({"vendor":"uuu","deviceType":"focuser","deviceNumber":9714})");
        EXPECT(error_number(response) == 0x500 && error_message(response) == "factory refused");
        EXPECT(sink.level_of("Error configuring device: factory refused") == LogLevel::Error);
        const CaseSink throwing({"Error configuring device"});
        EXPECT(error_message(route(router, "POST", "/management/v1/configuredevice",
                                   R"({"vendor":"uuu","deviceType":"focuser","deviceNumber":9714})"))
                   .rfind("Internal server error: test sink refused", 0) == 0);
    }

    {
        // case: configuredevice registers past a stored peer it cannot read and says why it skipped it
        const ScratchCwd cwd("configure-peer");
        std::ofstream("config/registered_devices.json")
            << R"([{"vendor":"uuu","deviceType":"focuser","deviceNumber":9715,"count":"many"}])";
        const CaseSink sink({"register_device_from_config: ignoring field"});
        alpacahttp::Router router([](catalog::DeviceCatalog& c) {
            c.add(uuu_schema(DeviceType::Focuser));
            catalog::Factory factory;
            factory.key = {"uuu", DeviceType::Focuser};
            factory.bind = [](const catalog::DeviceConfig&, int n, const catalog::BindContext&) {
                catalog::BindResult result;
                result.driver = std::make_unique<ProbeDriver>(DeviceType::Focuser, n);
                return result;
            };
            c.add(std::move(factory));
        });
        const auto response = route(router, "POST", "/management/v1/configuredevice",
                                    R"({"vendor":"uuu","deviceType":"focuser","deviceNumber":9716})");
        EXPECT(error_number(response) == 0);
        EXPECT(sink.level_of("register_device_from_config: ignoring a stored Persisted uuu focuser 9715 as a peer") ==
               LogLevel::Debug);
        unregister(DeviceType::Focuser, 9716);
    }

    {
        // case: an edit that names the device it replaces keeps that device when the new config is refused
        static const catalog::Field<bool> kFail{.key = "fail", .default_value = false};
        static const std::vector<catalog::FieldRef> fields{kCount.ref(), kFail.ref()};
        auto peers = std::make_shared<std::vector<int>>();
        const auto extend = [peers](catalog::DeviceCatalog& c) {
            for (const DeviceType type : {DeviceType::Focuser, DeviceType::Rotator}) {
                catalog::Schema schema = uuu_schema(type);
                schema.fields = fields;
                c.add(std::move(schema));
                catalog::Factory factory;
                factory.key = {"uuu", type};
                factory.bind = [peers, type](const catalog::DeviceConfig& config, int n,
                                             const catalog::BindContext& context) {
                    peers->clear();
                    for (const auto& peer : context.peers) peers->push_back(peer.device_number);
                    if (config.get(kFail)) throw std::runtime_error("factory refused");
                    catalog::BindResult result;
                    result.driver = std::make_unique<ProbeDriver>(type, n);
                    return result;
                };
                c.add(std::move(factory));
            }
        };
        const ScratchCwd cwd("replaces");
        const CaseSink sink;
        alpacahttp::Router router(extend);
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        const auto configure = [&router](const std::string& fields_text) {
            return route(router, "POST", "/management/v1/configuredevice", R"({"vendor":"uuu",)" + fields_text + "}");
        };
        const auto stored = [] {
            nlohmann::json devices = nlohmann::json::parse(read_text("config/registered_devices.json"));
            return devices.is_object() ? devices["devices"] : devices;
        };
        EXPECT(error_number(configure(R"("deviceType":"focuser","deviceNumber":9740,"count":1)")) == 0);
        EXPECT(error_number(configure(R"("deviceType":"focuser","deviceNumber":9741,"count":2)")) == 0);
        const auto original = registry.get_device(DeviceType::Focuser, 9740);
        const nlohmann::json before = stored();
        const std::string unique_id = original->get_unique_id();
        const std::string replaces =
            R"("replaces":{"deviceType":"focuser","deviceNumber":9740},"uniqueId":")" + unique_id + '"';

        // Refused by the factory, and because another device holds the number.
        EXPECT(error_number(configure(R"("deviceType":"rotator","deviceNumber":9742,"fail":true,)" + replaces)) != 0);
        EXPECT(error_number(configure(R"("deviceType":"focuser","deviceNumber":9741,)" + replaces)) != 0);
        EXPECT(registry.get_device(DeviceType::Focuser, 9740) == original);
        EXPECT(registry.get_device(DeviceType::Rotator, 9742) == nullptr);
        EXPECT(stored() == before);

        // Accepted at the same place, with the ID kept and the old entry no peer.
        EXPECT(error_number(configure(R"("deviceType":"focuser","deviceNumber":9740,"count":7,)" + replaces)) == 0);
        const auto edited = registry.get_device(DeviceType::Focuser, 9740);
        EXPECT(edited != nullptr && edited != original);
        EXPECT(edited->get_unique_id() == unique_id);
        EXPECT(*peers == std::vector<int>{9741});
        EXPECT(stored().size() == 2);
        EXPECT(stored()[0]["count"] == 7);
        EXPECT(!stored()[0].contains("replaces"));

        // Accepted with another type and number: the old entry goes.
        EXPECT(error_number(configure(R"("deviceType":"rotator","deviceNumber":9742,"count":8,)" + replaces)) == 0);
        EXPECT(registry.get_device(DeviceType::Focuser, 9740) == nullptr);
        EXPECT(registry.get_device(DeviceType::Rotator, 9742)->get_unique_id() == unique_id);
        EXPECT(stored().size() == 2);
        EXPECT(stored()[1]["deviceType"] == "rotator");

        // A device that is gone is no error: the edit adds it.
        EXPECT(error_number(configure(R"("deviceType":"focuser","deviceNumber":9743,)" + replaces)) == 0);

        for (const char* bad : {R"("replaces":3)", R"("replaces":{"deviceType":"focuser"})",
                                R"("replaces":{"deviceType":"focuser","deviceNumber":-1})"}) {
            EXPECT(error_message(configure(R"("deviceType":"focuser","deviceNumber":9744,)" + std::string(bad))) ==
                   "Field 'replaces' must be an object with a deviceType and a deviceNumber");
        }
        EXPECT(error_message(configure(R"("deviceType":"focuser","deviceNumber":9744,)"
                                       R"("replaces":{"deviceType":"toaster","deviceNumber":0})")) ==
               "Invalid device type: toaster");
        unregister(DeviceType::Focuser, 9741);
        unregister(DeviceType::Focuser, 9743);
        unregister(DeviceType::Rotator, 9742);
    }

    {
        // case: the password in a device address is masked for clients and kept through an edit
        static const catalog::Field<std::string> kFeed{.key = "feed", .default_value = "", .role = catalog::Role::Url};
        static const std::vector<catalog::FieldRef> fields{kCount.ref(), kFeed.ref()};
        auto seen = std::make_shared<std::vector<std::string>>();  // the address each bind received
        const auto extend = [seen](catalog::DeviceCatalog& c) {
            catalog::Schema schema = uuu_schema(DeviceType::Focuser);
            schema.fields = fields;
            c.add(std::move(schema));
            catalog::Factory factory;
            factory.key = {"uuu", DeviceType::Focuser};
            factory.bind = [seen](const catalog::DeviceConfig& config, int n, const catalog::BindContext&) {
                seen->push_back(config.get(kFeed));
                if (config.get(kCount) == 13) throw std::runtime_error("factory refused");
                catalog::BindResult result;
                result.driver = std::make_unique<ProbeDriver>(DeviceType::Focuser, n);
                return result;
            };
            c.add(std::move(factory));
        };
        const ScratchCwd cwd("url-password");
        const CaseSink sink;
        const std::string kPassword = "hunter2-p@ss";
        const std::string kStored = "http://joe:" + kPassword + "@feed.test/a.json";
        const std::string kMasked = "http://joe:********@feed.test/a.json";
        const auto shown = [&](alpacahttp::Router& router, const char* path) {
            const auto response = route(router, "GET", path);
            EXPECT(response.body().find("hunter2") == std::string::npos);
            const nlohmann::json listed = json_of(response);
            for (const auto& device : listed["Value"]) {
                if (device.value("DeviceNumber", -1) == 9745) return device["Config"];
            }
            return nlohmann::json();
        };
        const auto configure = [](alpacahttp::Router& router, const std::string& feed, const std::string& more) {
            return route(
                router, "POST", "/management/v1/configuredevice",
                R"({"vendor":"uuu","deviceType":"focuser","deviceNumber":9745,"feed":")" + feed + '"' + more + "}");
        };
        {
            alpacahttp::Router router(extend);
            // A mask with nothing stored is not a password.
            EXPECT(error_number(configure(router, kMasked, "")) == 0x401);
            EXPECT(error_number(configure(router, kStored, "")) == 0);
            const nlohmann::json config = shown(router, "/management/v1/configureddevices");
            EXPECT(config["feed"] == kMasked);
            const std::string edit = R"(,"replaces":{"deviceType":"focuser","deviceNumber":9745},"uniqueId":")" +
                                     config.value("uniqueId", "") + '"';

            // The edit form sends back what it was shown, here with another path.
            EXPECT(error_number(configure(router, "http://joe:********@feed.test/b.json", edit + R"(,"count":2)")) ==
                   0);
            EXPECT(seen->back() == "http://joe:" + kPassword + "@feed.test/b.json");
            EXPECT(read_text("config/registered_devices.json").find("********") == std::string::npos);
            // Not to another host, and not into a device of another ID.
            const auto elsewhere = configure(router, "http://joe:********@evil.test/a.json", edit);
            EXPECT(error_number(elsewhere) == 0x401);
            EXPECT(
                error_message(elsewhere) ==
                "Enter the password in feed again: the server keeps a password only for the address it was saved with");
            EXPECT(error_number(configure(router, kMasked, R"(,"uniqueId":"6f1c2b9e-0000-4000-8000-000000001818")")) ==
                   0x401);
            // A new password replaces it, and an address without one drops it.
            EXPECT(error_number(configure(router, "http://joe:other@feed.test/", edit)) == 0);
            EXPECT(seen->back() == "http://joe:other@feed.test/");
            EXPECT(error_number(configure(router, "http://feed.test/", edit)) == 0);
            EXPECT(seen->back() == "http://feed.test/");
            // Saved for the next part: a device whose factory refuses it at the next start.
            EXPECT(error_number(configure(router, kStored, edit)) == 0);
            std::string text = read_text("config/registered_devices.json");
            const std::string feed_key = "\"feed\"";
            text.insert(text.find(feed_key), "\"count\": 13, ");
            std::ofstream("config/registered_devices.json") << text;
            unregister(DeviceType::Focuser, 9745);
        }
        {
            alpacahttp::Router router(extend);
            EXPECT(shown(router, "/management/v1/faileddevices")["feed"] == kMasked);
        }
        EXPECT(!sink.any_contains("hunter2"));
    }

    {
        // case: a Secret field is kept in config/secrets.json (0600) and never returned
        // Issue #3195, decision 0004 rule 5: no management or config response, no log line and registered_devices.json
        // holds it; an edit that sends it empty keeps it, a new value replaces it, a device moved to another number has
        // none there, a restart reads it back, a removal deletes it at once, and an edit that never adds the device
        // again leaves it to the next start. Falsified by: router.cpp handle_configured_devices() returning the
        // registered config instead of the persisted entry (the key appears in configureddevices); also
        // fill_stored_secrets() not keeping a stored value for an empty field (the edit registers with no key); also
        // handle_remove_device() not deleting the key without keepSecrets (the removed device's key stays in
        // config/secrets.json).
        static const catalog::Field<std::string> kToken{
            .key = "token", .default_value = "", .required = true, .role = catalog::Role::Secret};
        static const std::vector<catalog::FieldRef> fields{kCount.ref(), kToken.ref()};
        const std::string kSecret = "s3cr3t-0123456789abcdef";
        const std::string kNewSecret = "n3w-s3cr3t-fedcba9876";
        auto seen = std::make_shared<std::vector<std::string>>();  // the token each bind received
        const auto extend = [seen](catalog::DeviceCatalog& c) {
            catalog::Schema schema = uuu_schema(DeviceType::Focuser);
            schema.fields = fields;
            c.add(std::move(schema));
            catalog::Factory factory;
            factory.key = {"uuu", DeviceType::Focuser};
            factory.bind = [seen](const catalog::DeviceConfig& config, int n, const catalog::BindContext&) {
                seen->push_back(config.get(kToken));
                catalog::BindResult result;
                result.driver = std::make_unique<ProbeDriver>(DeviceType::Focuser, n);
                return result;
            };
            c.add(std::move(factory));
        };
        const ScratchCwd cwd("secrets");
        const CaseSink sink;
        const auto leaks_nowhere = [&](alpacahttp::Router& router, const std::string& secret) {
            for (const char* path :
                 {"/management/v1/configureddevices", "/management/v1/faileddevices", "/management/v1/attacheddevices",
                  "/management/v1/devicecatalog", "/management/v1/description", "/management/apiversions"}) {
                const auto response = route(router, "GET", path);
                EXPECT(response.body().find(secret) == std::string::npos);
            }
            EXPECT(read_text("config/registered_devices.json").find(secret) == std::string::npos);
            EXPECT(!sink.any_contains(secret));
        };
        std::string unique_id;
        {
            alpacahttp::Router router(extend);
            // The key is required: an empty one with nothing stored is named as missing.
            EXPECT(error_number(route(router, "POST", "/management/v1/configuredevice",
                                      R"({"vendor":"uuu","deviceType":"focuser","deviceNumber":9730,"token":""})")) ==
                   0x401);
            const auto added =
                route(router, "POST", "/management/v1/configuredevice",
                      R"({"vendor":"uuu","deviceType":"focuser","deviceNumber":9730,"token":")" + kSecret + R"("})");
            EXPECT(error_number(added) == 0);
            EXPECT(!seen->empty() && seen->back() == kSecret);
            EXPECT(read_text("config/secrets.json").find(kSecret) != std::string::npos);
            EXPECT((fs::status("config/secrets.json").permissions() & fs::perms::all) ==
                   (fs::perms::owner_read | fs::perms::owner_write));
            leaks_nowhere(router, kSecret);
            nlohmann::json row;
            const nlohmann::json listed = json_of(route(router, "GET", "/management/v1/configureddevices"));
            for (const auto& device : listed["Value"]) {
                if (device.value("DeviceNumber", -1) == 9730) row = device;
            }
            EXPECT(row["SecretsSet"] == nlohmann::json::array({"token"}));
            EXPECT(!row["Config"].contains("token"));
            unique_id = row["Config"].value("uniqueId", "");
            EXPECT(!unique_id.empty());

            // The web UI's edit: remove with keepSecrets, then add again with the same ID and the key box left empty.
            const std::string edit_remove = R"({"deviceType":"focuser","deviceNumber":9730,"keepSecrets":true})";
            EXPECT(error_number(route(router, "POST", "/management/v1/removedevice", edit_remove)) == 0);
            EXPECT(error_number(route(router, "POST", "/management/v1/configuredevice",
                                      R"({"vendor":"uuu","deviceType":"focuser","deviceNumber":9730,"count":2,)"
                                      R"("token":"","uniqueId":")" +
                                          unique_id + R"("})")) == 0);
            EXPECT(seen->back() == kSecret);
            // A new key replaces it (an edit again).
            EXPECT(error_number(route(router, "POST", "/management/v1/removedevice", edit_remove)) == 0);
            EXPECT(error_number(route(router, "POST", "/management/v1/configuredevice",
                                      R"({"vendor":"uuu","deviceType":"focuser","deviceNumber":9730,"token":")" +
                                          kNewSecret + R"(","uniqueId":")" + unique_id + R"("})")) == 0);
            EXPECT(seen->back() == kNewSecret);
            EXPECT(read_text("config/secrets.json").find(kSecret) == std::string::npos);
            leaks_nowhere(router, kNewSecret);
            // Moved to another number in an edit, the device has no key there: the empty box is named as missing,
            // and the key entered for the new number is found there.
            EXPECT(error_number(route(router, "POST", "/management/v1/removedevice", edit_remove)) == 0);
            EXPECT(error_number(route(router, "POST", "/management/v1/configuredevice",
                                      R"({"vendor":"uuu","deviceType":"focuser","deviceNumber":9731,"token":"",)"
                                      R"("uniqueId":")" +
                                          unique_id + R"("})")) == 0x401);
            EXPECT(error_number(route(router, "POST", "/management/v1/configuredevice",
                                      R"({"vendor":"uuu","deviceType":"focuser","deviceNumber":9731,"token":")" +
                                          kNewSecret + R"(","uniqueId":")" + unique_id + R"("})")) == 0);
            EXPECT(seen->back() == kNewSecret);
            // keepSecrets must be a boolean.
            EXPECT(error_message(route(router, "POST", "/management/v1/removedevice",
                                       R"({"deviceType":"focuser","deviceNumber":9731,"keepSecrets":"yes"})")) ==
                   "Field 'keepSecrets' must be a boolean (got string)");
            unregister(DeviceType::Focuser, 9731);
        }
        {
            // A restart reads the key back for the stored device.
            alpacahttp::Router router(extend);
            EXPECT(seen->back() == kNewSecret);
            leaks_nowhere(router, kNewSecret);
            // A removal that is no edit deletes the key at once.
            EXPECT(error_number(route(router, "POST", "/management/v1/removedevice",
                                      R"({"deviceType":"focuser","deviceNumber":9731})")) == 0);
            EXPECT(read_text("config/secrets.json").find(kNewSecret) == std::string::npos);
            // An edit that removes and never adds the device again leaves its key to the next start.
            EXPECT(error_number(route(router, "POST", "/management/v1/configuredevice",
                                      R"({"vendor":"uuu","deviceType":"focuser","deviceNumber":9732,"token":")" +
                                          kSecret + R"("})")) == 0);
            EXPECT(error_number(route(router, "POST", "/management/v1/removedevice",
                                      R"({"deviceType":"focuser","deviceNumber":9732,"keepSecrets":true})")) == 0);
            EXPECT(read_text("config/secrets.json").find(kSecret) != std::string::npos);
        }
        {
            alpacahttp::Router router(extend);
            EXPECT(read_text("config/secrets.json").find(kSecret) == std::string::npos);
            EXPECT(sink.level_of("Removed the secrets of 1 device(s) no longer configured") == LogLevel::Info);
        }
        {
            // An unknown device type declares no Secret field: the registration refuses the type and stores no key.
            alpacahttp::Router router(extend);
            EXPECT(error_number(route(router, "POST", "/management/v1/configuredevice",
                                      R"({"vendor":"uuu","deviceType":"bogus","deviceNumber":9733,"token":")" +
                                          kSecret + R"("})")) != 0);
            EXPECT(read_text("config/secrets.json").find(kSecret) == std::string::npos);
            // A key that cannot be saved is used for the session, and the reply says it was not saved.
            std::error_code ec;
            fs::remove("config/secrets.json", ec);
            fs::create_directory("config/secrets.json");  // the save's rename cannot replace a directory
            const auto unsaved =
                route(router, "POST", "/management/v1/configuredevice",
                      R"({"vendor":"uuu","deviceType":"focuser","deviceNumber":9734,"token":")" + kSecret + R"("})");
            EXPECT(error_number(unsaved) == 0);
            EXPECT(json_of(unsaved).value("Value", "") ==
                   "Device registered successfully. Warning: its secret settings are in use for this session but could "
                   "NOT be saved");
            EXPECT(seen->back() == kSecret);
            EXPECT(!sink.any_contains(kSecret));
            fs::permissions("config", fs::perms::owner_read | fs::perms::owner_exec);
            const auto both =
                route(router, "POST", "/management/v1/configuredevice",
                      R"({"vendor":"uuu","deviceType":"focuser","deviceNumber":9735,"token":")" + kSecret + R"("})");
            fs::permissions("config", fs::perms::owner_all);
            EXPECT(error_number(both) == 0);
            EXPECT(json_of(both).value("Value", "") ==
                   "Device registered successfully. Warning: its secret settings are in use for this session but could "
                   "NOT be saved. This change applies to this session but could NOT be written to "
                   "config/registered_devices.json (see the server log)");
            unregister(DeviceType::Focuser, 9735);
            unregister(DeviceType::Focuser, 9734);
            fs::remove_all("config/secrets.json", ec);
        }
    }

    {
        // case: configuredevice and removedevice warn when the device list cannot be saved
        EditRig rig("device-save-warning");
        const auto post = [&](const std::string& call, const std::string& body) {
            const auto response = route(rig.router, "POST", "/management/v1/" + call, body);
            EXPECT(error_number(response) == 0);
            return json_of(response).value("Value", "");
        };
        const auto add = EditRig::config("telescope", 9750);
        const auto remove = EditRig::device("telescope", 9750);
        EXPECT(post("configuredevice", add) == "Device registered successfully");
        EXPECT(post("removedevice", remove) == "Device removed successfully");

        fs::permissions("config", fs::perms::owner_read | fs::perms::owner_exec);
        const auto registered = post("configuredevice", add);
        EXPECT(EditRig::telescope(9750) != nullptr);
        const auto removed = post("removedevice", remove);
        EXPECT(EditRig::telescope(9750) == nullptr);
        fs::permissions("config", fs::perms::owner_all);
        const std::string warning =
            ". Warning: This change applies to this session but could NOT be written to "
            "config/registered_devices.json (see the server log)";
        EXPECT(registered == "Device registered successfully" + warning);
        EXPECT(removed == "Device removed successfully" + warning);
    }

    {
        // case: a device added at the number while removedevice destroys the old driver keeps its stored entry
        // Issue #3922: the driver's destructor runs the add, as another request does during a slow teardown.
        static const catalog::Field<std::string> kToken{
            .key = "token", .default_value = "", .required = true, .role = catalog::Role::Secret};
        static const std::vector<catalog::FieldRef> fields{kCount.ref(), kToken.ref()};
        struct SlowTeardown final : ProbeDriver {
            using ProbeDriver::ProbeDriver;
            ~SlowTeardown() override {
                if (on_destroyed) on_destroyed();
            }
            std::function<void()> on_destroyed;
        };
        SlowTeardown* made = nullptr;
        const ScratchCwd cwd("remove_readd");
        const auto extend = [&made](catalog::DeviceCatalog& c) {
            catalog::Schema schema = uuu_schema(DeviceType::Focuser);
            schema.fields = fields;
            c.add(std::move(schema));
            catalog::Factory factory;
            factory.key = {"uuu", DeviceType::Focuser};
            factory.bind = [&made](const catalog::DeviceConfig&, int n, const catalog::BindContext&) {
                auto driver = std::make_unique<SlowTeardown>(DeviceType::Focuser, n);
                made = driver.get();
                catalog::BindResult result;
                result.driver = std::move(driver);
                return result;
            };
            c.add(std::move(factory));
        };
        alpacahttp::Router router(extend);
        const std::string body = R"({"vendor":"uuu","deviceType":"focuser","deviceNumber":9741,"token":)";
        EXPECT(error_number(route(router, "POST", "/management/v1/configuredevice", body + R"("old-key"})")) == 0);
        const auto stored_id = [&router] {
            std::string id;  // of the stored entry; empty when only the running device is listed
            const auto listed = json_of(route(router, "GET", "/management/v1/configureddevices"));
            for (const auto& row : listed["Value"]) {
                if (row.value("DeviceNumber", -1) != 9741) continue;
                id = row.value("Config", nlohmann::json::object()).value("uniqueId", "");
            }
            return id;
        };
        const std::string id = stored_id();
        EXPECT(!id.empty());
        int added = -1;
        made->on_destroyed = [&] {
            added = error_number(route(router, "POST", "/management/v1/configuredevice",
                                       body + R"("new-key","uniqueId":")" + id + R"("})"));
        };
        EXPECT(error_number(route(router, "POST", "/management/v1/removedevice",
                                  R"({"deviceType":"focuser","deviceNumber":9741})")) == 0);
        EXPECT(added == 0);
        EXPECT(stored_id() == id);
        EXPECT(read_text("config/registered_devices.json").find("9741") != std::string::npos);
        EXPECT(read_text("config/secrets.json").find("new-key") != std::string::npos);
        unregister(DeviceType::Focuser, 9741);
    }

    {
        // case: a removedevice sent while configuredevice adds the device leaves it in no list (#4021)
        EditRig rig("remove_during_add");
        std::optional<EditRig::Other> removal;
        // The new driver is in the registry and its entry is not stored yet.
        rig.sink.on_line("Registered Uuu focuser", [&] {
            removal.emplace(rig, "removedevice", EditRig::device("focuser", 9750));
            removal->answered(EditRig::kMeanwhile);
        });
        EXPECT(rig.post("configuredevice", EditRig::config("focuser", 9750)) == 0);
        EXPECT(removal->answer() == 0);
        EXPECT(EditRig::agreed_id("focuser", 9750).empty());
    }

    {
        // case: a removedevice sent while an edit replaces the device leaves the new one in no list (#4021)
        EditRig rig("remove_during_edit");
        EXPECT(rig.post("configuredevice", EditRig::config("focuser", 9750)) == 0);
        std::optional<EditRig::Other> removal;
        rig.sink.on_line("Registered Uuu focuser", [&] {
            removal.emplace(rig, "removedevice", EditRig::device("focuser", 9750));
            removal->answered(EditRig::kMeanwhile);
        });
        EXPECT(rig.post("configuredevice", EditRig::config("focuser", 9750, 9750)) == 0);
        EXPECT(removal->answer() == 0);
        EXPECT(EditRig::agreed_id("focuser", 9750).empty());
    }

    {
        // case: a device added at the number of an edit in progress is refused when the refused edit keeps it (#4021)
        EditRig rig("add_during_refused_edit");
        EXPECT(rig.post("configuredevice", EditRig::config("focuser", 9750)) == 0);
        const std::string id = EditRig::agreed_id("focuser", 9750);
        std::optional<EditRig::Other> add;
        // The old driver is out of the registry while the new one is built.
        rig.hooks->on_bind = [&] {
            add.emplace(rig, "configuredevice", EditRig::config("focuser", 9750));
            add->answered(EditRig::kMeanwhile);
            throw std::runtime_error("factory refused");
        };
        EXPECT(rig.post("configuredevice", EditRig::config("focuser", 9751, 9750)) != 0);
        EXPECT(add->answer() == 0x401);
        EXPECT(!id.empty() && EditRig::agreed_id("focuser", 9750) == id);
        EXPECT(EditRig::agreed_id("focuser", 9751).empty());
    }

    {
        // case: an updatedevice sent while an edit replaces the telescope is kept in the new entry (#4021)
        EditRig rig("update_during_edit");
        EXPECT(rig.post("configuredevice", EditRig::config("telescope", 9750)) == 0);
        std::optional<EditRig::Other> update;
        rig.sink.on_line("Registered Uuu telescope", [&] {
            update.emplace(rig, "updatedevice", R"({"deviceType":"telescope","deviceNumber":9750,"focalLength":0.5})");
            update->answered(EditRig::kMeanwhile);
        });
        EXPECT(rig.post("configuredevice", EditRig::config("telescope", 9750, 9750)) == 0);
        EXPECT(update->answer() == 0);
        EXPECT(!EditRig::agreed_id("telescope", 9750).empty());
        EXPECT(EditRig::stored("telescope", 9750).value("focalLength", 0.0) == 0.5);
    }

    {
        // case: edits that wait for a slow Connect of their device do not stop the edit of another device (#4021)
        EditRig rig("slow_connect");
        EXPECT(rig.post("configuredevice", EditRig::config("focuser", 9750)) == 0);
        EXPECT(rig.post("configuredevice", EditRig::config("focuser", 9751)) == 0);
        std::promise<void> connecting;
        std::promise<void> release;
        {
            const auto slow = std::dynamic_pointer_cast<ProbeDriver>(
                alpacacore::management::DeviceRegistry::instance().get_device(DeviceType::Focuser, 9750));
            slow->on_connecting = [&] {
                connecting.set_value();
                release.get_future().wait();
            };
        }
        std::thread client(
            [&] { static_cast<void>(route(rig.router, "PUT", "/api/v1/focuser/9750/connected", "Connected=true")); });
        connecting.get_future().wait();
        EditRig::Other removal(rig, "removedevice", EditRig::device("focuser", 9750));
        EditRig::Other edit(rig, "configuredevice", EditRig::config("focuser", 9750, 9750));
        EXPECT(!removal.answered(EditRig::kMeanwhile) && !edit.answered(EditRig::kMeanwhile));
        EditRig::Other other(rig, "configuredevice", EditRig::config("focuser", 9752, 9751));
        EXPECT(other.answered(EditRig::kLong));
        EXPECT(other.answer() == 0);
        EXPECT(!EditRig::agreed_id("focuser", 9752).empty());
        release.set_value();
        client.join();
        EXPECT(removal.answer() == 0 && edit.answer() == 0);
        static_cast<void>(EditRig::agreed_id("focuser", 9750));  // either one may run first
    }

    {
        // case: a driver that an edit or a removal destroys does not hold up the next edit of its device (#4021)
        for (const std::string call : {"configuredevice", "removedevice"}) {
            // The destructor waits for another edit of its device, as a slow teardown meets one.
            EditRig rig("slow_teardown");
            EXPECT(rig.post("configuredevice", EditRig::config("focuser", 9750)) == 0);
            std::optional<EditRig::Other> next;
            bool answered = false;
            std::string id;
            rig.hooks->on_destroyed = [&] {
                id = EditRig::agreed_id("focuser", 9750);
                next.emplace(rig, "configuredevice", EditRig::config("focuser", 9751, 9750));
                answered = next->answered(EditRig::kLong);
            };
            const bool edit = call == "configuredevice";
            EXPECT(rig.post(call, edit ? EditRig::config("focuser", 9750, 9750) : EditRig::device("focuser", 9750)) ==
                   0);
            EXPECT(answered);
            EXPECT(next->answer() == 0);
            EXPECT(id.empty() != edit);
            EXPECT(EditRig::agreed_id("focuser", 9750).empty());
            EXPECT(!EditRig::agreed_id("focuser", 9751).empty());
        }
    }

    {
        // case: a site written while an edit registers the telescope wins over the site of the form (#4033)
        EditRig rig("site_during_edit");
        const std::string add = EditRig::config("telescope", 9750);
        const std::string edit = EditRig::config("telescope", 9750, 9750);
        const auto latitude = [] { return EditRig::stored("telescope", 9750).value("siteLatitude", 0.0); };
        // The new device is in the registry and its entry is not stored yet.
        const auto write_during = [&](const std::string& body, double value) {
            std::optional<EditRig::Other> write;
            bool answered = false;
            rig.sink.on_line("Registered Uuu telescope", [&] {
                write.emplace([&] { return rig.put_latitude(9750, value); });
                answered = write->answered(EditRig::kLong);
            });
            EXPECT(rig.post("configuredevice", body) == 0);
            EXPECT(answered && write->answer() == 0);
        };
        write_during(EditRig::with(add, {{"siteLatitude", 10.0}}), 11.0);
        EXPECT(latitude() == 11.0);
        // Also when the stored entry holds that value already and only the form differs.
        write_during(EditRig::with(edit, {{"siteLatitude", 20.0}}), 11.0);
        EXPECT(latitude() == 11.0);
        // An edit sent after the write is the last to write the site.
        EXPECT(rig.post("configuredevice", EditRig::with(edit, {{"siteLatitude", 30.0}})) == 0);
        EXPECT(latitude() == 30.0);
        // The opt-out in the form applies to the new device.
        write_during(EditRig::with(edit, {{"siteLatitude", 40.0}, {"learnSiteFromClient", false}}), 11.0);
        EXPECT(latitude() == 40.0);
    }

    {
        // case: a site written while an edit waits for a slow Connect does not wait and moves with the device (#4033)
        EditRig rig("site_during_slow_connect");
        EXPECT(rig.post("configuredevice", EditRig::config("telescope", 9750)) == 0);
        std::promise<void> connecting;
        std::promise<void> release;
        EditRig::telescope(9750)->on_connecting = [&] {
            connecting.set_value();
            release.get_future().wait();
        };
        std::thread client(
            [&] { static_cast<void>(route(rig.router, "PUT", "/api/v1/telescope/9750/connected", "Connected=true")); });
        connecting.get_future().wait();
        const std::weak_ptr<ProbeTelescope> old = EditRig::telescope(9750);
        const long owners = old.use_count();
        EditRig::Other edit(rig, "configuredevice",
                            EditRig::with(EditRig::config("telescope", 9751, 9750), {{"siteLatitude", 20.0}}));
        // The edit holds the old driver when it waits for the Connect; its reservation is earlier.
        const auto deadline = std::chrono::steady_clock::now() + EditRig::kLong;
        while (old.use_count() == owners && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        EXPECT(old.use_count() > owners);
        EditRig::Other write([&] { return rig.put_latitude(9750, 11.0); });
        EXPECT(write.answered(EditRig::kLong));
        EXPECT(!edit.answered(std::chrono::milliseconds(0)));
        release.set_value();
        client.join();
        EXPECT(write.answer() == 0 && edit.answer() == 0);
        EXPECT(!EditRig::agreed_id("telescope", 9751).empty() && EditRig::agreed_id("telescope", 9750).empty());
        EXPECT(EditRig::stored("telescope", 9751).value("siteLatitude", 0.0) == 11.0);
        EXPECT(rig.hooks->built_latitude == 11.0);  // the running driver has the site of the entry
    }

    {
        // case: a site written during an edit that is refused stays in the entry of the old telescope (#4033)
        EditRig rig("site_during_refused_edit");
        EXPECT(rig.post("configuredevice", EditRig::config("telescope", 9750)) == 0);
        // A client that is still in the old driver when the edit takes that driver out.
        std::promise<void> writing;
        std::promise<void> release;
        EditRig::telescope(9750)->on_site = [&] {
            writing.set_value();
            release.get_future().wait();
        };
        EditRig::Other write([&] { return rig.put_latitude(9750, 11.0); });
        writing.get_future().wait();
        rig.hooks->on_bind = [&] {
            release.set_value();
            EXPECT(write.answered(EditRig::kLong));
            throw std::runtime_error("factory refused");
        };
        EXPECT(rig.post("configuredevice",
                        EditRig::with(EditRig::config("telescope", 9751, 9750), {{"siteLatitude", 20.0}})) != 0);
        EXPECT(write.answer() == 0);
        EXPECT(!EditRig::agreed_id("telescope", 9750).empty() && EditRig::agreed_id("telescope", 9751).empty());
        EXPECT(EditRig::stored("telescope", 9750).value("siteLatitude", 0.0) == 11.0);
    }

    {
        // case: a site written while the telescope is removed goes to no entry, a later one included (#4033)
        enum class Written : std::uint8_t { AfterRemoval, WhileAdded, AfterAdd };
        for (const Written when : {Written::AfterRemoval, Written::WhileAdded, Written::AfterAdd}) {
            EditRig rig("site_during_removal");
            EXPECT(rig.post("configuredevice", EditRig::config("telescope", 9750)) == 0);
            const std::string id = EditRig::agreed_id("telescope", 9750);
            std::promise<void> writing;
            std::promise<void> release;
            EditRig::telescope(9750)->on_site = [&] {
                writing.set_value();
                release.get_future().wait();
            };
            EditRig::Other write([&] { return rig.put_latitude(9750, 11.0); });
            writing.get_future().wait();
            EXPECT(rig.post("removedevice", EditRig::device("telescope", 9750)) == 0);
            const auto finish = [&] {
                release.set_value();
                EXPECT(write.answered(EditRig::kLong));
            };
            if (when == Written::AfterRemoval) finish();
            EXPECT(EditRig::agreed_id("telescope", 9750).empty());
            // Another telescope gets the number and the ID, while the old driver can still answer its client.
            if (when == Written::WhileAdded) rig.sink.on_line("Registered Uuu telescope", finish);
            EXPECT(rig.post("configuredevice", EditRig::with(EditRig::config("telescope", 9750), {{"uniqueId", id}})) ==
                   0);
            EXPECT(EditRig::agreed_id("telescope", 9750) == id);
            if (when == Written::AfterAdd) finish();
            EXPECT(write.answer() == 0);
            EXPECT(!EditRig::stored("telescope", 9750).contains("siteLatitude"));
        }
    }

    {
        // case: a site written while an edit makes the telescope a focuser is not in the focuser's entry (#4033)
        EditRig rig("site_during_type_change");
        EXPECT(rig.post("configuredevice", EditRig::config("telescope", 9750)) == 0);
        std::promise<void> writing;
        std::promise<void> release;
        EditRig::telescope(9750)->on_site = [&] {
            writing.set_value();
            release.get_future().wait();
        };
        EditRig::Other write([&] { return rig.put_latitude(9750, 11.0); });
        writing.get_future().wait();
        rig.sink.on_line("Registered Uuu focuser", [&] {
            release.set_value();
            EXPECT(write.answered(EditRig::kLong));
        });
        EXPECT(rig.post("configuredevice",
                        EditRig::with(EditRig::config("focuser", 9750),
                                      {{"replaces", nlohmann::json::parse(EditRig::device("telescope", 9750))}})) == 0);
        EXPECT(write.answer() == 0);
        EXPECT(!EditRig::agreed_id("focuser", 9750).empty() && EditRig::agreed_id("telescope", 9750).empty());
        EXPECT(!EditRig::stored("focuser", 9750).contains("siteLatitude"));
    }

    {
        // case: a failed save of learned identity reaches the driver so it can retry
        EditRig rig("learned_write_failure");
        EXPECT(rig.post("configuredevice", EditRig::config("focuser", 9750)) == 0);
        const auto learn = [&] { rig.hooks->learned_at_connect(EditRig::learned_port("retry")); };
        fs::permissions("config", fs::perms::owner_read | fs::perms::owner_exec);
        bool failed = false;
        try {
            learn();
        } catch (const alpacacore::AlpacaException&) {
            failed = true;
        }
        fs::permissions("config", fs::perms::owner_all);
        EXPECT(failed);
        rig.hooks->learned_at_connect(EditRig::learned_port("renamed"));
        EXPECT(EditRig::stored("focuser", 9750).value("portPath", "") == "renamed");
        learn();
        EXPECT(EditRig::stored("focuser", 9750).value("portPath", "") == "retry");
    }

    {
        // case: an identity that a Connect learns while its device is registered is in the stored entry (#4033)
        EditRig rig("learned_during_edit");
        const auto port = [] { return EditRig::stored("focuser", 9750).value("portPath", std::string()); };
        const auto learn = [&] { rig.hooks->learned_at_connect(EditRig::learned_port("learned")); };
        rig.sink.on_line("Registered Uuu focuser", learn);
        EXPECT(rig.post("configuredevice", EditRig::config("focuser", 9750)) == 0);
        EXPECT(port() == "learned");
        rig.sink.on_line("Registered Uuu focuser", learn);
        EXPECT(rig.post("configuredevice", EditRig::config("focuser", 9750, 9750)) == 0);
        EXPECT(port() == "learned");
    }

    {
        // case: an identity that the replaced driver learns is not stored for a device at another index (#4033)
        EditRig rig("learned_by_old_driver");
        const auto edit_to_unit = [&](int unit) {
            // The Connect of the old driver ends while the edit registers the new one.
            rig.hooks->on_bind = [learn = rig.hooks->learned_at_connect] { learn(EditRig::learned_port("learned")); };
            EXPECT(rig.post("configuredevice",
                            EditRig::with(EditRig::config("focuser", 9750, 9750), {{"unitIndex", unit}})) == 0);
            return EditRig::stored("focuser", 9750).value("portPath", std::string());
        };
        EXPECT(rig.post("configuredevice", EditRig::with(EditRig::config("focuser", 9750), {{"unitIndex", 0}})) == 0);
        EXPECT(edit_to_unit(1).empty());
        EXPECT(edit_to_unit(0).empty());
        EXPECT(edit_to_unit(0) == "learned");  // the same unit, so the same device
    }

    {
        // case: a site that ends in the old driver after the edit is stored for the new device (#4033)
        EditRig rig("site_after_edit");
        EXPECT(rig.post("configuredevice", EditRig::config("telescope", 9750)) == 0);
        const std::string first_id = EditRig::agreed_id("telescope", 9750);
        // Edits telescope `from` with `more` in the form while one client is still in its driver.
        const auto write_across = [&](int from, int to, double value, const nlohmann::json& more) {
            std::promise<void> writing;
            std::promise<void> release;
            EditRig::telescope(from)->on_site = [&] {
                writing.set_value();
                release.get_future().wait();
            };
            EditRig::Other write([&] { return rig.put_latitude(from, value); });
            writing.get_future().wait();
            nlohmann::json form{{"siteLatitude", 50.0}};
            form.update(more);
            EXPECT(rig.post("configuredevice", EditRig::with(EditRig::config("telescope", to, from), form)) == 0);
            EXPECT(EditRig::stored("telescope", to).value("siteLatitude", 0.0) == 50.0);
            release.set_value();
            EXPECT(write.answer() == 0);
            EXPECT(EditRig::stored("telescope", to).value("siteLatitude", 0.0) == value);
            return EditRig::agreed_id("telescope", to);
        };
        EXPECT(write_across(9750, 9751, 11.0, {{"uniqueId", first_id}}) == first_id);  // another number
        const std::string second_id = write_across(9751, 9751, 12.0, nlohmann::json::object());
        EXPECT(second_id != first_id);  // a form without the ID gets a new one
        EXPECT(write_across(9751, 9750, 13.0, nlohmann::json::object()) != second_id);
        // Two edits later, and back at the first ID.
        std::promise<void> writing;
        std::promise<void> release;
        const auto oldest = EditRig::telescope(9750);
        oldest->on_site = [&] {
            writing.set_value();
            release.get_future().wait();
        };
        EditRig::Other write([&] { return rig.put_latitude(9750, 14.0); });
        writing.get_future().wait();
        EXPECT(rig.post("configuredevice", EditRig::config("telescope", 9750, 9750)) == 0);
        EXPECT(rig.post("configuredevice",
                        EditRig::with(EditRig::config("telescope", 9751, 9750), {{"uniqueId", first_id}})) == 0);
        release.set_value();
        EXPECT(write.answer() == 0);
        EXPECT(EditRig::agreed_id("telescope", 9751) == first_id);
        EXPECT(rig.hooks->replaces_device_number == 9750);
        EXPECT(EditRig::stored("telescope", 9751).value("siteLatitude", 0.0) == 14.0);
    }

    {
        // case: a new device with an ID that an edit replaced writes to its own entry during its add (#4033)
        EditRig rig("new_device_with_old_id");
        EXPECT(rig.post("configuredevice", EditRig::config("telescope", 9750)) == 0);
        const std::string old_id = EditRig::agreed_id("telescope", 9750);
        EXPECT(rig.post("configuredevice", EditRig::config("telescope", 9750, 9750)) == 0);
        const nlohmann::json other = EditRig::stored("telescope", 9750);
        EXPECT(other.value("uniqueId", "") != old_id);
        rig.sink.on_line("Registered Uuu telescope", [&] {
            EXPECT(rig.put_latitude(9752, 77.0) == 0);
            rig.hooks->learned_at_connect(EditRig::learned_port("learned"));
        });
        EXPECT(rig.post("configuredevice", EditRig::with(EditRig::config("telescope", 9752),
                                                         {{"uniqueId", old_id}, {"siteLatitude", 2.0}})) == 0);
        EXPECT(EditRig::agreed_id("telescope", 9752) == old_id);
        EXPECT(EditRig::stored("telescope", 9752).value("siteLatitude", 0.0) == 77.0);
        EXPECT(EditRig::stored("telescope", 9752).value("portPath", "") == "learned");
        EXPECT(EditRig::stored("telescope", 9750) == other);
        // After the add too, each telescope has its own entry.
        EXPECT(rig.put_latitude(9750, 5.0) == 0);
        EXPECT(EditRig::stored("telescope", 9750).value("siteLatitude", 0.0) == 5.0);
        EXPECT(EditRig::stored("telescope", 9752).value("siteLatitude", 0.0) == 77.0);
    }

    {
        // case: a late write of a replaced driver does not go to a new device that has its ID (#4033)
        for (const bool during_add : {true, false}) {
            EditRig rig("late_write_with_taken_id");
            EXPECT(rig.post("configuredevice", EditRig::config("telescope", 9750)) == 0);
            const std::string old_id = EditRig::agreed_id("telescope", 9750);
            const auto old_learned = rig.hooks->learned_at_connect;
            std::promise<void> writing;
            std::promise<void> release;
            EditRig::telescope(9750)->on_site = [&] {
                writing.set_value();
                release.get_future().wait();
                old_learned(EditRig::learned_port("old"));
            };
            EditRig::Other write([&] { return rig.put_latitude(9750, 11.0); });
            writing.get_future().wait();
            EXPECT(rig.post("configuredevice", EditRig::config("telescope", 9750, 9750)) == 0);
            const auto finish = [&] {
                release.set_value();
                EXPECT(write.answered(EditRig::kLong));
            };
            if (during_add) rig.sink.on_line("Registered Uuu telescope", finish);
            EXPECT(rig.post("configuredevice", EditRig::with(EditRig::config("telescope", 9752),
                                                             {{"uniqueId", old_id}, {"siteLatitude", 2.0}})) == 0);
            if (!during_add) finish();
            EXPECT(write.answer() == 0);
            EXPECT(EditRig::agreed_id("telescope", 9752) == old_id);
            EXPECT(EditRig::stored("telescope", 9752).value("siteLatitude", 0.0) == 2.0);
            EXPECT(!EditRig::stored("telescope", 9752).contains("portPath"));
            // Both are stored for the device that replaced the telescope of the old driver.
            EXPECT(EditRig::stored("telescope", 9750).value("siteLatitude", 0.0) == 11.0);
            EXPECT(EditRig::stored("telescope", 9750).value("portPath", "") == "old");
        }
    }

    {
        // case: an identity that the replaced driver learns does not replace the one that the edit selects (#4033)
        EditRig rig("learned_other_identity");
        const auto port = [] { return EditRig::stored("focuser", 9750).value("portPath", std::string()); };
        const auto learn = [&] { return rig.hooks->learned_at_connect; };
        const std::string add = EditRig::config("focuser", 9750);
        const std::string edit = EditRig::config("focuser", 9750, 9750);
        EXPECT(rig.post("configuredevice", add) == 0);
        // The same driver can learn another unit at a later connect.
        learn()(EditRig::learned_port("first"));
        learn()(EditRig::learned_port("A"));
        EXPECT(port() == "A");
        const auto old = learn();
        rig.hooks->on_bind = [old] { old(EditRig::learned_port("A")); };
        const std::string id = EditRig::agreed_id("focuser", 9750);
        EXPECT(rig.post("configuredevice", EditRig::with(edit, {{"uniqueId", id}, {"portPath", "B"}})) == 0);
        EXPECT(port() == "B");
        old(EditRig::learned_port("A"));  // and after the edit
        EXPECT(port() == "B");
        // A form that selects the unit as the entry did, in other words: the default value for an absent one.
        rig.hooks->on_bind = [now = learn()] { now(EditRig::learned_port("C")); };
        EXPECT(rig.post("configuredevice", EditRig::with(edit, {{"portPath", "B"}, {"unitIndex", 0}})) == 0);
        EXPECT(port() == "C");
        // The user cleared the identity, to select by the index.
        rig.hooks->on_bind = [now = learn()] { now(EditRig::learned_port("D")); };
        EXPECT(rig.post("configuredevice", edit) == 0);
        EXPECT(port().empty());
    }

    {
        // case: a stored entry whose selector is dropped at the start stores the identity that it learns (#4033)
        nlohmann::json entry = nlohmann::json::parse(EditRig::config("focuser", 9750));
        entry["unitIndex"] = -5;
        EditRig rig("learned_after_dropped_selector", nlohmann::json::array({entry}));
        EXPECT(!EditRig::agreed_id("focuser", 9750).empty());
        EXPECT(!EditRig::stored("focuser", 9750).contains("unitIndex"));
        rig.hooks->learned_at_connect(EditRig::learned_port("learned"));
        EXPECT(EditRig::stored("focuser", 9750).value("portPath", std::string()) == "learned");
    }

    {
        // case: both 403 replies echo the ClientTransactionID by the rule of the refused request (#4021)
        alpacahttp::Router router;
        router.set_host_check_enabled(true);
        struct Row {
            const char* method;
            const char* target;
            const char* body;
            int id;
        };
        const std::string device = "/api/v1/focuser/0/move";
        const std::string device_query = device + "?clienttransactionid=9";
        for (const Row& row : {
                 // A device request, as DeviceCall reads it: a PUT its body, under the exact name only.
                 Row{"PUT", device.c_str(), "Position=1&ClientTransactionID=7", 7},
                 Row{"PUT", device.c_str(), "Position=1&clienttransactionid=7", 0},
                 Row{"PUT", device.c_str(), R"({"ClientTransactionID":5})", 5},
                 Row{"PUT", device.c_str(), R"({"clienttransactionid":5})", 0},
                 Row{"PUT", device_query.c_str(), "Position=1", 0},
                 Row{"POST", device_query.c_str(), R"({"ClientTransactionID":5})", 0},
                 // A management request: the query, else the JSON body, in any casing.
                 Row{"POST", "/management/v1/restart", R"({"clienttransactionid":5})", 5},
                 Row{"POST", "/management/v1/restart?clienttransactionid=9", R"({"ClientTransactionID":5})", 9},
             }) {
            for (const std::string headers :
                 {"Host: attacker.example\r\n", "Host: localhost\r\nOrigin: http://a.b\r\n"}) {
                alpacahttp::Request request;
                EXPECT(request.parse(std::string(row.method) + " " + row.target + " HTTP/1.1\r\n" + headers +
                                     "Content-Length: " + std::to_string(std::strlen(row.body)) + "\r\n\r\n" +
                                     row.body));
                const auto response = router.route(request, 1);
                EXPECT(response.status_code() == 403);
                EXPECT(json_of(response).value("ClientTransactionID", -1) == row.id);
            }
        }
    }

    {
        // case: removedevice refuses an unknown device type and answers a failure after the removal
        const ScratchCwd cwd("remove");
        alpacahttp::Router router;
        const auto unknown =
            route(router, "POST", "/management/v1/removedevice", R"({"deviceType":"gizmo","deviceNumber":1})");
        EXPECT(error_number(unknown) == 0x401 && error_message(unknown) == "Invalid device type: gizmo");
        const Registered registered(std::make_shared<ProbeDriver>(DeviceType::Focuser, 9717));
        const CaseSink sink({"Removed device"});
        const auto failed =
            route(router, "POST", "/management/v1/removedevice", R"({"deviceType":"focuser","deviceNumber":9717})");
        EXPECT(error_number(failed) == 0x500);
        EXPECT(sink.level_of("Error removing device: ") == LogLevel::Error);
        const Registered again(std::make_shared<ProbeDriver>(DeviceType::Focuser, 9717));
        const CaseSink throwing({"Removed device", "Error removing device"});
        EXPECT(error_message(route(router, "POST", "/management/v1/removedevice",
                                   R"({"deviceType":"focuser","deviceNumber":9717})"))
                   .rfind("Internal server error: test sink refused", 0) == 0);
    }

    {
        // case: updatedevice refuses a missing device type, answers a driver failure and warns when it cannot save
        const ScratchCwd cwd("update");
        std::ofstream("config/registered_devices.json")
            << R"([{"vendor":"uuu","deviceType":"telescope","deviceNumber":9718}])";
        std::shared_ptr<ProbeTelescope> made;
        alpacahttp::Router router([&made](catalog::DeviceCatalog& c) {
            c.add(uuu_schema(DeviceType::Telescope));
            c.add(catalog::Factory{{"uuu", DeviceType::Telescope}, [&made](const catalog::DeviceConfig&, int n) {
                                       auto telescope = std::make_unique<ProbeTelescope>(n);
                                       made = std::shared_ptr<ProbeTelescope>(telescope.get(), [](auto*) {});
                                       return std::unique_ptr<alpacacore::AlpacaDriver>(std::move(telescope));
                                   }});
        });
        EXPECT(made != nullptr);
        const CaseSink sink;
        const auto missing = route(router, "POST", "/management/v1/updatedevice?ClientTransactionID=21",
                                   R"({"deviceNumber":9718,"focalLength":1.0})");
        EXPECT(error_number(missing) == 0x401 && json_of(missing).value("ClientTransactionID", 0) == 21);
        made->aperture_fails = true;
        const auto failed = route(router, "POST", "/management/v1/updatedevice",
                                  R"({"deviceType":"telescope","deviceNumber":9718,"apertureDiameter":0.2})");
        made->aperture_fails = false;
        EXPECT(error_number(failed) == 0x500 && error_message(failed) == "aperture refused");
        EXPECT(sink.level_of("Error updating device: aperture refused") == LogLevel::Error);
        fs::permissions("config", fs::perms::owner_read | fs::perms::owner_exec);
        const auto unsaved = route(router, "POST", "/management/v1/updatedevice",
                                   R"({"deviceType":"telescope","deviceNumber":9718,"focalLength":0.5})");
        EXPECT(error_number(unsaved) == 0);
        EXPECT(json_of(unsaved).value("Value", "") ==
               "Device updated successfully. Warning: This change applies to this session but could NOT be written to "
               "config/registered_devices.json (see the server log)");
        EXPECT(sink.level_of("Telescope 9718 optics are in use for this session but") == LogLevel::Warn);
        made->set_connected(true);
        const auto site = route(router, "PUT", "/api/v1/telescope/9718/sitelatitude", "SiteLatitude=12.5");
        EXPECT(error_number(site) == 0);
        EXPECT(sink.level_of("Telescope 9718 (uuu): client siteLatitude = 12.500000 is in use for this session but") ==
               LogLevel::Warn);
        fs::permissions("config", fs::perms::owner_all);
        unregister(DeviceType::Telescope, 9718);
    }

    {
        // case: a start logs and goes on when a device cannot move its saved state or apply its power-on state
        const ScratchCwd cwd("start-state");
        std::ofstream("config/registered_devices.json")
            << R"([{"vendor":"uuu","deviceType":"focuser","deviceNumber":9719}])";
        const CaseSink sink;
        {
            alpacahttp::Router router([](catalog::DeviceCatalog& c) {
                c.add(uuu_schema(DeviceType::Focuser));
                c.add(catalog::Factory{{"uuu", DeviceType::Focuser}, [](const catalog::DeviceConfig&, int n) {
                                           auto probe = std::make_unique<ProbeDriver>(DeviceType::Focuser, n);
                                           probe->state_moves_fail = true;
                                           return std::unique_ptr<alpacacore::AlpacaDriver>(std::move(probe));
                                       }});
            });
            EXPECT(alpacacore::management::DeviceRegistry::instance().get_device(DeviceType::Focuser, 9719) != nullptr);
        }
        EXPECT(sink.level_of("Could not move the saved state of ") == LogLevel::Warn);
        EXPECT(sink.level_of("Could not apply the power-on state of ") == LogLevel::Warn);
        unregister(DeviceType::Focuser, 9719);
    }

    {
        // case: a second shutdown while the first callback still runs keeps both delayed threads
        alpacahttp::Router router;
        std::mutex mutex;
        std::condition_variable cv;
        int entered = 0;
        bool release = false;
        router.set_shutdown_callback([&] {
            std::unique_lock<std::mutex> lock(mutex);
            ++entered;
            cv.notify_all();
            cv.wait_for(lock, std::chrono::seconds(10), [&] { return release; });
        });
        EXPECT(route(router, "POST", "/management/v1/shutdown", "{}").status_code() == 200);
        {
            std::unique_lock<std::mutex> lock(mutex);
            EXPECT(cv.wait_for(lock, std::chrono::seconds(10), [&] { return entered == 1; }));
        }
        EXPECT(route(router, "POST", "/management/v1/shutdown", "{}").status_code() == 200);
        EXPECT(router.delayed_thread_count_for_test() == 2);
        {
            std::lock_guard<std::mutex> lock(mutex);
            release = true;
        }
        cv.notify_all();
        router.cancel_delayed_callback();
    }

    {
        // case: synctime sets the clock from a Value field
        alpacahttp::Router router;
        std::int64_t set_to = 0;
        router.set_host_clock_hooks(
            [] { return false; },
            [&set_to](std::chrono::system_clock::time_point t, std::string&) {
                set_to = std::chrono::duration_cast<std::chrono::seconds>(t.time_since_epoch()).count();
                return true;
            });
        const auto response = route(router, "POST", "/management/v1/synctime", R"({"Value":1790467200})");
        EXPECT(error_number(response) == 0);
        EXPECT(set_to == 1790467200);
    }

    {
        // case: logs serves today's file as text with its download name and reports a file it cannot read
        const ScratchCwd cwd("logs");
        fs::create_directories("logdir");
        const CaseSink sink;
        EXPECT(alpacahttp::util::configure_log_directory((cwd.dir / "logdir").string(), true) ==
               (cwd.dir / "logdir").string());
        alpacacore::logging::set_log_sink([](LogLevel, std::string_view, std::string_view) {});
        const std::string today = today_log_name();
        std::ofstream(cwd.dir / "logdir" / today) << "line one\n";
        alpacahttp::Router router;
        const auto text = route(router, "GET", "/management/v1/logs?format=TEXT&download=1");
        EXPECT(text.get_header("Content-Type") == "text/plain" && text.body() == "line one\n");
        EXPECT(text.get_header("Content-Disposition") == "attachment; filename=\"" + today + "\"");
        fs::permissions(cwd.dir / "logdir" / today, fs::perms::none);
        const auto locked = route(router, "GET", "/management/v1/logs");
        EXPECT(error_number(locked) == 0x500);
        EXPECT(error_message(locked).rfind("Failed to read log file: ", 0) == 0);
        fs::permissions(cwd.dir / "logdir" / today, fs::perms::owner_all);
        alpacahttp::util::configure_log_directory("", false);
    }

    {
        // case: logfiles lists, reads, downloads and deletes log files and reports what fails
        const ScratchCwd cwd("logfiles");
        const fs::path logdir = cwd.dir / "logdir";
        fs::create_directories(logdir);
        const CaseSink sink;
        EXPECT(alpacahttp::util::configure_log_directory(logdir.string(), true) == logdir.string());
        alpacacore::logging::set_log_sink([](LogLevel, std::string_view, std::string_view) {});
        std::ofstream(logdir / "alpacabridge-2020-01-01.log") << "no newline";
        std::ofstream(logdir / "alpacabridge-2020-01-02.log") << "second\n";
        alpacahttp::Router router;

        // configure_log_directory() opened today's file too.
        const auto list = json_of(route(router, "GET", "/management/v1/logfiles"));
        EXPECT(list["Value"]["Files"].size() == 3);
        const auto item = route(router, "GET", "/management/v1/logfiles/alpacabridge-2020-01-02.log?download=1");
        EXPECT(item.body() == "second\n" &&
               item.get_header("Content-Disposition") == "attachment; filename=\"alpacabridge-2020-01-02.log\"");
        const auto missing = route(router, "GET", "/management/v1/logfiles/alpacabridge-2020-01-09.log");
        EXPECT(error_message(missing) == "Failed to read log file: Log file not found");

        fs::permissions(logdir / "alpacabridge-2020-01-02.log", fs::perms::none);
        const auto archive = route(router, "GET", "/management/v1/logfiles?download=1");
        fs::permissions(logdir / "alpacabridge-2020-01-02.log", fs::perms::owner_all);
        EXPECT(archive.get_header("Content-Type") == "application/gzip");
        std::string text(4096, '\0');
        {
            z_stream stream{};
            EXPECT(inflateInit2(&stream, 15 + 16) == Z_OK);
            stream.next_in = reinterpret_cast<Bytef*>(const_cast<char*>(archive.body().data()));
            stream.avail_in = static_cast<uInt>(archive.body().size());
            stream.next_out = reinterpret_cast<Bytef*>(text.data());
            stream.avail_out = static_cast<uInt>(text.size());
            EXPECT(inflate(&stream, Z_FINISH) == Z_STREAM_END);
            text.resize(stream.total_out);
            inflateEnd(&stream);
        }
        EXPECT(text.find("===== alpacabridge-2020-01-01.log =====\nno newline\n\n") != std::string::npos);
        EXPECT(text.find("===== alpacabridge-2020-01-02.log =====\n[unable to read: ") != std::string::npos);

        for (bool* knob : {&g_deflate_init_fails, &g_deflate_fails}) {
            *knob = true;
            const auto failed = route(router, "GET", "/management/v1/logfiles?download=1&ClientTransactionID=6");
            *knob = false;
            EXPECT(error_number(failed) == 0x500 && json_of(failed).value("ClientTransactionID", 0) == 6);
            EXPECT(error_message(failed).rfind("Failed to build log archive: ", 0) == 0);
        }

        fs::permissions(logdir, fs::perms::owner_read | fs::perms::owner_exec);
        const auto refused = route(router, "DELETE", "/management/v1/logfiles");
        const auto refused_item = route(router, "DELETE", "/management/v1/logfiles/alpacabridge-2020-01-01.log");
        fs::permissions(logdir, fs::perms::owner_all);
        EXPECT(error_message(refused) ==
               "Failed to delete log files (deleted 0 of 3 before the failure); see the server log for details");
        EXPECT(error_message(refused_item).rfind("Failed to delete log file: ", 0) == 0);
        const auto deleted = route(router, "DELETE", "/management/v1/logfiles/alpacabridge-2020-01-01.log");
        EXPECT(json_of(deleted)["Value"]["Deleted"] == "alpacabridge-2020-01-01.log");
        const auto all = route(router, "DELETE", "/management/v1/logfiles");
        EXPECT(json_of(all)["Value"]["DeletedCount"] == 2);
        alpacahttp::util::configure_log_directory("", false);
    }

    {
        // case: the wifi routes pass each request to the manager and answer its result
        const ScratchCwd cwd("wifi");
        auto& nm = alpacahttp::test::fake_nm_bus();
        nm.reset();
        nm.nl.cap_net_admin = true;
        const std::string wlan0 = nm.add_device("wlan0").path;
        nm.add_access_point(wlan0, "Cafe", 2412, 20);
        nm.script("RequestScan", {-EBUSY});
        auto router_owner = std::make_unique<alpacahttp::Router>();
        alpacahttp::Router& router = *router_owner;
        const auto ok = [&](const std::string& method, const std::string& sub, const std::string& body = "") {
            const auto response = route(router, method, "/management/v1/wifi/" + sub + "?ClientTransactionID=2", body);
            EXPECT(error_number(response) == 0);
            EXPECT(json_of(response).value("ClientTransactionID", 0) == 2);
            return json_of(response)["Value"];
        };
        EXPECT((ok("PUT", "radio", R"({"Enabled":false})") == nlohmann::json{{"Enabled", false}}));
        EXPECT(!nm.wireless_enabled);
        nm.wireless_enabled = true;
        EXPECT(ok("GET", "scan")[0]["Ssid"] == "Cafe");
        ok("PUT", "profiles", R"({"Ssid":"Home","Passphrase":"password1","Autoconnect":false,"Priority":-3})");
        EXPECT(nm.connections.size() == 1);
        const auto profiles = ok("GET", "profiles");
        EXPECT(profiles.size() == 1);
        const std::string uuid = profiles[0].value("Uuid", "");
        EXPECT((ok("PUT", "connect", nlohmann::json{{"Uuid", uuid}}.dump()) == nlohmann::json{{"Connecting", true}}));
        EXPECT((ok("DELETE", "profiles/" + uuid) == nlohmann::json{{"Deleted", true}}));
        EXPECT(nm.connections.empty());
        ok("PUT", "ap", R"({"Ssid":"Rig","Passphrase":"password1","Band":"bg","Channel":6,"Enabled":true})");
        EXPECT(ok("GET", "ap").value("Ssid", "") == "Rig");
        EXPECT((ok("PUT", "country", R"({"Alpha2":"DE"})") == nlohmann::json{{"Alpha2", "DE"}}));
        EXPECT((ok("GET", "country") == nlohmann::json{{"Alpha2", "DE"}}));
        router_owner.reset();  // releases the manager's bus
        nm.reset();
    }

    {
        // case: PUT wifi/ap stores Autoconnect apart from Enabled, and follows Enabled without it (#4414)
        const ScratchCwd cwd("wifi-autoconnect");
        auto& nm = alpacahttp::test::fake_nm_bus();
        nm.reset();
        nm.add_device("wlan0");
        {
            alpacahttp::Router router;
            for (const auto& [fields, expected] : std::vector<std::pair<std::string, bool>>{
                     {R"("Enabled":false,"Autoconnect":true)", true},
                     {R"("Enabled":false)", false},
                     {R"("Enabled":true)", true},
                     {R"("Enabled":false,"Autoconnect":"true")", false}}) {  // a wrong type is left out
                const auto put = route(router, "PUT", "/management/v1/wifi/ap",
                                       R"({"Ssid":"Rig","Passphrase":"password1","Band":"bg",)" + fields + "}");
                EXPECT(error_number(put) == 0 && json_of(put)["Value"]["Autoconnect"] == expected);
                EXPECT(json_of(route(router, "GET", "/management/v1/wifi/ap"))["Value"]["Autoconnect"] == expected);
            }
        }
        nm.reset();
    }

    {
        // case: a wifi failure that is not a WiFi error is answered as an internal one
        const ScratchCwd cwd("wifi-internal");
        auto& nm = alpacahttp::test::fake_nm_bus();
        nm.reset();
        nm.add_device("wlan0", "aa:bb:cc:dd:ee:01");
        std::ofstream("config/wifi_client_adapter") << "aa:bb:cc:dd:ee:99\n";
        const CaseSink sink({"wifi: "});
        {
            alpacahttp::Router router;
            const auto response = route(router, "GET", "/management/v1/wifi/scan");
            EXPECT(error_number(response) == 0x500);
            EXPECT(error_message(response).rfind("WiFi (internal): test sink refused", 0) == 0);
        }
        nm.reset();
    }

    {
        // case: a software update failure that is not an update error is answered as an internal one
        class ThrowingBackend final : public alpacahttp::util::SoftwareUpdateBackend {
        public:
            std::string fetch_url(const std::string&, std::chrono::milliseconds) override {
                throw std::runtime_error("fetch exploded");
            }
            void start_installer() override {}
            alpacahttp::util::InstallerState installer_state() override { return {}; }
            alpacahttp::util::UpdateChannel read_channel() override { throw std::runtime_error("channel exploded"); }
            void start_channel_switch(alpacahttp::util::UpdateChannel) override {}
            alpacahttp::util::InstallerState channel_switch_state() override { return {}; }
        };
        alpacahttp::Router router;
        router.set_software_update_manager(std::make_unique<alpacahttp::util::SoftwareUpdateManager>(
            alpacahttp::util::SoftwareUpdateSettings{alpacahttp::kVersion, alpacahttp::util::kDefaultPackagesUrl,
                                                     "alpacabridge", "", ""},
            std::make_unique<ThrowingBackend>()));
        const auto response = route(router, "GET", "/management/v1/update/status");
        EXPECT(error_number(response) == 0x500);
        EXPECT(error_message(response) == "Software update (internal): channel exploded");
        router.set_suite_install_manager(std::make_unique<alpacahttp::util::SuiteInstallManager>(
            alpacahttp::util::SuiteInstallSettings{}, std::make_unique<ThrowingBackend>(),
            std::make_unique<ThrowingBackend>(), nullptr));
        const auto suite = route(router, "GET", "/management/v1/suite/status");
        EXPECT(error_number(suite) == 0x500);
        EXPECT(error_message(suite) == "Suite install (internal): channel exploded");
    }

    {
        // case: a localtime link whose target names no zoneinfo directory reports no zone
        const ScratchCwd cwd("timezone");
        fs::create_symlink("Europe/Berlin", "localtime");
        EXPECT(alpacahttp::util::host_time_zone(nullptr, cwd.dir.string()).empty());
    }

    std::cout << "Router management tests passed\n";
    return 0;
}
