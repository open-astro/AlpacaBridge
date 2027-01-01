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

#include <alpacacore/async_connectable.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/camera_frame_request.h>
#include <alpacacore/util/capture_session.h>
#include <alpacacore/util/device_name.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_epoch.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/gphoto/gphoto_camera_driver.h>
#include <alpacacore/vendor/gphoto/gphoto_sdk_wrapper.h>
#include <alpacacore/version.h>
#include <libraw/libraw.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace alpacacore::vendor::gphoto {

namespace {

constexpr const char* kLogTag = "GPhoto";

// The frame-request texts (#2261) in GPhoto's words. A DSLR bins 1 only.
constexpr util::CameraRequestTexts kRequestTexts = [] {
    util::CameraRequestTexts texts;
    texts.duration_overflow = "Exposure duration out of range";
    texts.bin_not_positive = "Binning not supported by DSLR cameras";
    texts.bin_not_supported = "Binning not supported by DSLR cameras";
    texts.start_negative = "ROI start must be non-negative";
    texts.frame_size_not_positive = "ROI is not valid for exposure";
    texts.frame_above_sensor = "ROI extends beyond sensor bounds";
    return texts;
}();
static_assert(util::all_texts_set(kRequestTexts), "every frame-request text is set");
constexpr int kDslrBins[] = {1};

std::string to_lower(std::string_view s) {
    std::string out(s);
    std::transform(out.begin(), out.end(), out.begin(), [](unsigned char c) { return std::tolower(c); });
    return out;
}

// Parses a libgphoto2 shutter-speed choice string ("1/200", "30", "bulb", or
// the raw PTP fraction form "65535/65535") into seconds. Returns nullopt for
// the bulb sentinel -- callers treat that as "no fixed duration".
std::optional<double> parse_shutter_speed_seconds(const std::string& choice) {
    std::string lower = to_lower(choice);
    if (lower == "bulb" || lower == "65535/65535") {
        return std::nullopt;
    }
    auto slash = choice.find('/');
    try {
        if (slash != std::string::npos) {
            double numerator = std::stod(choice.substr(0, slash));
            double denominator = std::stod(choice.substr(slash + 1));
            if (denominator == 0.0) return std::nullopt;
            return numerator / denominator;
        }
        return std::stod(choice);
    } catch (const std::exception&) {
        return std::nullopt;
    }
}

// Picks the RAW image-quality choice from a camera's "imageformat"/
// "imagequality" widget: prefers a pure-RAW choice (e.g. "NEF (Raw)") over a
// combined RAW+JPEG one (e.g. "NEF+JPEG Fine"), so only one file per capture
// needs downloading and decoding.
std::optional<std::string> pick_raw_format_choice(const std::vector<std::string>& choices) {
    std::optional<std::string> raw_plus_other;
    for (const auto& choice : choices) {
        std::string lower = to_lower(choice);
        bool has_raw = lower.find("raw") != std::string::npos || lower.find("nef") != std::string::npos ||
                       lower.find("cr2") != std::string::npos || lower.find("cr3") != std::string::npos ||
                       lower.find("arw") != std::string::npos;
        if (!has_raw) continue;
        bool combined = lower.find('+') != std::string::npos || lower.find("jpeg") != std::string::npos ||
                        lower.find("jpg") != std::string::npos;
        if (!combined) {
            return choice;
        }
        if (!raw_plus_other) {
            raw_plus_other = choice;
        }
    }
    return raw_plus_other;
}

// Sensor geometry (width/height/Bayer phase/max ADU) is not knowable from
// libgphoto2 metadata -- it only comes from decoding a real captured RAW
// frame with libraw (see .github/instructions/gphoto.instructions.md). That is identical for
// every camera of the same model, so once it has been learned for a given
// model on this rig it is cached to disk (keyed by the model string, not
// the individual device) and never needs a priming capture again -- not on
// the next Connect, not after a reboot, and not for a second camera of the
// same model. AlpacaCore does not do JSON (see "Core Architecture" in AGENTS.md), so this is a
// deliberately tiny tab-separated flat file rather than pulling in a JSON
// dependency for five integers.
constexpr const char* kSensorCacheRelativePath = "config/gphoto_sensor_cache.tsv";

struct CachedSensorGeometry {
    int width{};
    int height{};
    int bayer_offset_x{};
    int bayer_offset_y{};
    int max_adu{};
};

std::optional<CachedSensorGeometry> load_cached_sensor_geometry(const std::string& model) {
    std::ifstream in(kSensorCacheRelativePath);
    if (!in) return std::nullopt;
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream iss(line);
        std::string entry_model;
        if (!std::getline(iss, entry_model, '\t') || entry_model != model) {
            continue;
        }
        CachedSensorGeometry g;
        if (iss >> g.width >> g.height >> g.bayer_offset_x >> g.bayer_offset_y >> g.max_adu) {
            return g;
        }
    }
    return std::nullopt;
}

CachedSensorGeometry cached_geometry_of(const DecodedFrame& d) {
    return {d.width, d.height, d.bayer_offset_x, d.bayer_offset_y, d.max_adu};
}

void store_cached_sensor_geometry(const std::string& model, const CachedSensorGeometry& g) {
    if (model.find('\t') != std::string::npos || model.find('\n') != std::string::npos) {
        return;  // Defensive: a model string can't corrupt the flat-file format.
    }
    std::filesystem::path path(kSensorCacheRelativePath);
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);

    // Rewrite the file with every other model's line preserved and this
    // model's entry appended fresh. The file holds one line per distinct
    // camera model this rig has ever primed -- trivially small.
    std::vector<std::string> other_lines;
    {
        std::ifstream in(path);
        std::string line;
        while (std::getline(in, line)) {
            std::istringstream iss(line);
            std::string entry_model;
            if (std::getline(iss, entry_model, '\t') && entry_model != model) {
                other_lines.push_back(line);
            }
        }
    }
    std::ofstream out(path, std::ios::trunc);
    if (!out) {
        ALPACA_LOG_WARN(kLogTag, "Unable to persist gphoto sensor geometry cache to " + path.string());
        return;
    }
    for (const auto& line : other_lines) {
        out << line << '\n';
    }
    out << model << '\t' << g.width << '\t' << g.height << '\t' << g.bayer_offset_x << '\t' << g.bayer_offset_y << '\t'
        << g.max_adu << '\n';
}

// Physical pixel pitch (microns) for interchangeable-lens Nikon/Canon bodies
// libgphoto2 recognizes. Unlike sensor width/height/Bayer phase (learned
// from a decoded RAW frame, see prime_sensor_geometry_and_cache above),
// pixel pitch cannot be derived at runtime -- LibRaw exposes crop geometry,
// not photosite spacing, and libgphoto2's own metadata has no field for it
// either. This table is sourced from each model's published sensor
// width/resolution spec, not from anything the camera itself reports, so
// PixelSizeX/Y stay 0.0 (ASCOM "unknown") for any model not listed here --
// every fixed-lens PTP compact/camcorder libgphoto2 also supports, plus any
// interchangeable-lens body released after this table was last updated.
// Canon's Rebel/Kiss/EOS-number triplets are the same physical sensor sold
// under different regional names, so they appear as separate entries here
// with identical values -- libgphoto2 reports whichever name matches the
// camera's actual USB product ID, which varies by region for some bodies.
// A constant array, not a map built at first use: nothing runs to construct it. Searched in order; each model
// appears once.
struct KnownPixelSize {
    std::string_view model;
    double um;
};

std::span<const KnownPixelSize> known_pixel_size_um_table() {
    static constexpr KnownPixelSize table[] = {
        {"Canon Digital Rebel XT", 6.4},
        {"Canon EOS 1000D", 5.7},
        {"Canon EOS 100D", 4.3},
        {"Canon EOS 10D", 7.4},
        {"Canon EOS 1100D", 5.2},
        {"Canon EOS 1200D", 4.3},
        {"Canon EOS 1300D", 4.3},
        {"Canon EOS 1500D", 3.72},
        {"Canon EOS 1D C", 6.95},
        {"Canon EOS 1D Mark II", 8.2},
        {"Canon EOS 1D Mark III", 7.2},
        {"Canon EOS 1D Mark IV", 5.7},
        {"Canon EOS 1D X", 6.9},
        {"Canon EOS 1D X MarkII", 6.56},
        {"Canon EOS 1D X MarkIII", 6.56},
        {"Canon EOS 2000D", 3.72},
        {"Canon EOS 200D", 3.72},
        {"Canon EOS 20D", 6.4},
        {"Canon EOS 250D", 3.72},
        {"Canon EOS 300D", 7.4},
        {"Canon EOS 30D", 6.4},
        {"Canon EOS 350D", 6.4},
        {"Canon EOS 4000D", 4.3},
        {"Canon EOS 400D", 5.7},
        {"Canon EOS 40D", 5.7},
        {"Canon EOS 450D", 5.2},
        {"Canon EOS 500D", 4.7},
        {"Canon EOS 50D", 4.7},
        {"Canon EOS 550D", 4.3},
        {"Canon EOS 5D", 8.2},
        {"Canon EOS 5D Mark II", 6.4},
        {"Canon EOS 5D Mark III", 6.25},
        {"Canon EOS 5D Mark IV", 5.36},
        {"Canon EOS 5DS", 4.14},
        {"Canon EOS 5DS R", 4.14},
        {"Canon EOS 600D", 4.3},
        {"Canon EOS 60D", 4.3},
        {"Canon EOS 650D", 4.3},
        {"Canon EOS 6D", 6.55},
        {"Canon EOS 6d Mark II", 5.75},
        {"Canon EOS 700D", 4.3},
        {"Canon EOS 70D", 4.1},
        {"Canon EOS 750D", 3.72},
        {"Canon EOS 760D", 3.72},
        {"Canon EOS 77D", 3.72},
        {"Canon EOS 7D", 4.3},
        {"Canon EOS 7D MarkII", 4.1},
        {"Canon EOS 800D", 3.72},
        {"Canon EOS 80D", 3.72},
        {"Canon EOS 850D", 3.72},
        {"Canon EOS 90D", 3.2},
        {"Canon EOS D30", 10.5},
        {"Canon EOS D60", 7.4},
        {"Canon EOS Digital Rebel", 7.4},
        {"Canon EOS Digital Rebel XTi", 5.7},
        {"Canon EOS Kiss Digital", 7.4},
        {"Canon EOS Kiss Digital N", 6.4},
        {"Canon EOS Kiss Digital X", 5.7},
        {"Canon EOS Kiss X2", 5.2},
        {"Canon EOS Kiss X3", 4.7},
        {"Canon EOS M", 4.3},
        {"Canon EOS M10", 4.3},
        {"Canon EOS M100", 3.72},
        {"Canon EOS M2", 4.3},
        {"Canon EOS M200", 3.72},
        {"Canon EOS M3", 3.72},
        {"Canon EOS M5", 3.72},
        {"Canon EOS M50", 3.72},
        {"Canon EOS M50m2", 3.72},
        {"Canon EOS M6", 3.72},
        {"Canon EOS M6 Mark II", 3.2},
        {"Canon EOS R", 5.34},
        {"Canon EOS R10", 3.72},
        {"Canon EOS R5", 4.39},
        {"Canon EOS R5 C", 4.39},
        {"Canon EOS R6", 6.56},
        {"Canon EOS R6m2", 5.98},
        {"Canon EOS R7", 3.2},
        {"Canon EOS RP", 5.75},
        {"Canon EOS Rebel T1i", 4.7},
        {"Canon EOS Rebel T6", 4.3},
        {"Canon EOS Rebel T7i", 3.72},
        {"Canon EOS Rebel T8i", 3.72},
        {"Canon EOS Rebel XSi", 5.2},
        {"Canon Rebel T2i", 4.3},
        {"Canon Rebel T3", 5.2},
        {"Canon Rebel T3i", 4.3},
        {"Canon Rebel T4i", 4.3},
        {"Nikon D100", 7.8},
        {"Nikon D2H SLR", 9.6},
        {"Nikon D2Hs", 9.6},
        {"Nikon D2X SLR", 5.5},
        {"Nikon D3", 8.45},
        {"Nikon D50", 7.8},
        {"Nikon DSC D100", 7.8},
        {"Nikon DSC D200", 6.1},
        {"Nikon DSC D2Xs", 5.5},
        {"Nikon DSC D300", 5.5},
        {"Nikon DSC D3000", 6.1},
        {"Nikon DSC D300s", 5.5},
        {"Nikon DSC D3100", 5.0},
        {"Nikon DSC D3200", 3.86},
        {"Nikon DSC D3300", 3.92},
        {"Nikon DSC D3400", 3.92},
        {"Nikon DSC D3500", 3.92},
        {"Nikon DSC D3s", 8.45},
        {"Nikon DSC D3x", 5.94},
        {"Nikon DSC D4", 7.3},
        {"Nikon DSC D40", 7.8},
        {"Nikon DSC D40x", 6.1},
        {"Nikon DSC D4s", 7.3},
        {"Nikon DSC D5", 6.45},
        {"Nikon DSC D500", 4.2},
        {"Nikon DSC D5000", 5.5},
        {"Nikon DSC D5100", 4.78},
        {"Nikon DSC D5200", 3.92},
        {"Nikon DSC D5300", 3.91},
        {"Nikon DSC D5500", 3.92},
        {"Nikon DSC D5600", 3.92},
        {"Nikon DSC D6", 6.45},
        {"Nikon DSC D60", 6.1},
        {"Nikon DSC D600", 5.97},
        {"Nikon DSC D610", 5.97},
        {"Nikon DSC D70", 7.8},
        {"Nikon DSC D700", 8.45},
        {"Nikon DSC D7000", 4.78},
        {"Nikon DSC D70s", 7.8},
        {"Nikon DSC D7100", 3.92},
        {"Nikon DSC D7200", 3.92},
        {"Nikon DSC D750", 5.97},
        {"Nikon DSC D7500", 4.2},
        {"Nikon DSC D780", 5.94},
        {"Nikon DSC D80", 6.1},
        {"Nikon DSC D800", 4.88},
        {"Nikon DSC D800E", 4.88},
        {"Nikon DSC D810", 4.88},
        {"Nikon DSC D810A", 4.88},
        {"Nikon DSC D850", 4.35},
        {"Nikon DSC D90", 5.5},
        {"Nikon DSC Df", 7.3},
        {"Nikon J1", 3.4},
        {"Nikon J2", 3.4},
        {"Nikon J3", 2.87},
        {"Nikon J4", 2.52},
        {"Nikon J5", 2.37},
        {"Nikon S1", 3.4},
        {"Nikon S2", 2.87},
        {"Nikon V1", 3.4},
        {"Nikon V2", 2.87},
        {"Nikon V3", 2.52},
        {"Nikon Z30", 4.2},
        {"Nikon Z5", 5.97},
        {"Nikon Z50", 4.2},
        {"Nikon Z6", 5.94},
        {"Nikon Z6_2", 5.94},
        {"Nikon Z7", 4.35},
        {"Nikon Z7_2", 4.35},
        {"Nikon Z8", 4.35},
        {"Nikon Z9", 4.35},
        {"Nikon Zfc", 4.2},
    };
    return table;
}

// A handful of pre-PTP-era Nikon bodies (e.g. the D100) are reachable over
// two different protocols and libgphoto2 names them differently depending
// which one matched -- strip any such suffix so both spellings resolve to
// the same table entry above (whose keys are already suffix-free).
std::string strip_connection_mode_suffix(const std::string& model) {
    static const std::vector<std::string> kSuffixes = {" (PTP mode)",    " (PTP Mode)",    " (PTP)",
                                                       " (normal mode)", " (Normal mode)", " (Sierra Mode)"};
    for (const auto& suffix : kSuffixes) {
        if (model.size() > suffix.size() && model.compare(model.size() - suffix.size(), suffix.size(), suffix) == 0) {
            return model.substr(0, model.size() - suffix.size());
        }
    }
    return model;
}

std::optional<double> find_known_pixel_size_um(std::string_view model) {
    for (const auto& entry : known_pixel_size_um_table()) {
        if (entry.model == model) return entry.um;
    }
    return std::nullopt;
}

double lookup_known_pixel_size_um(const std::string& model) {
    if (const auto um = find_known_pixel_size_um(model)) return *um;
    return find_known_pixel_size_um(strip_connection_mode_suffix(model)).value_or(0.0);
}

}  // namespace

class GPhotoCameraDriver : public CameraDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    GPhotoCameraDriver(int device_number, int camera_index, GPhotoSDK& sdk, RawDecoder& decoder,
                       util::TaskClock& clock = util::default_task_clock(), const GPhotoOptions& options = {})
        : AsyncConnectable("GPhoto"),
          device_number_(device_number),
          camera_index_(camera_index),
          sdk_(sdk),
          decoder_(decoder),
          clock_(clock),
          options_(options),
          session_(kLogTag, clock_, kWatchdogMargin, kBodyStopWait) {
        seams_.exposure_spawn.bind(session_);
        seams_.usb_watch_spawn.bind(usb_watch_);
        session_.set_cancel_gap_for_testing([this] { seams_.cancel_gap(); });
        preload_camera_info_locked();
    }

    ~GPhotoCameraDriver() override {
        shutdown_connection();
        usb_watch_.cancel_all_and_join();
        session_.disconnect_and_join();  // the body is gone before the camera closes
        if (link_.is_open()) {
            try {
                set_connected(false);  // NOLINT(clang-analyzer-optin.cplusplus.VirtualCall): most-derived class
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN(kLogTag, "Error during destruction: " + std::string(e.what()));
            }
        }
    }

    // --- AlpacaDriver ---

    int get_device_number() const override { return device_number_; }

    std::string get_name() const override {
        const_cast<GPhotoCameraDriver*>(this)->refresh_cached_camera_info_if_needed();
        std::lock_guard<std::mutex> lock(mutex_);
        // libgphoto2's model starts with the camera's maker, so it is brand + model once its qualifiers are gone.
        return camera_info_valid_ ? util::without_qualifiers(camera_info_.model) : "GPhoto Camera";
    }

    DeviceType get_device_type() const override { return DeviceType::Camera; }

    std::string fallback_unique_id() const override {
        // Review PR #485 round 4: camera_info_.port (the libgphoto2 USB bus
        // path, e.g. "usb:001,005") is not a stable identity -- it changes
        // across an unplug/replug (the bus device number increments) and
        // even across a power-off/power-on within the same session, since a
        // DSLR that was off at Connect-preload time and powered on later
        // re-enumerates with a new port. Unlike the other camera vendors
        // here, libgphoto2/PTP exposes no serial number to key on instead,
        // so device_number_ -- the stable, config-assigned Alpaca device
        // slot -- is the only identifier that doesn't change under the
        // camera's own power state.
        return "GPHOTO_" + std::to_string(device_number_);
    }

    // A qualifier the Name drops ("(Control)") is kept here, with the model as libgphoto2 reports it.
    std::string get_description() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (camera_info_valid_ && util::without_qualifiers(camera_info_.model) != camera_info_.model) {
            return "DSLR / Mirrorless Camera Driver, " + camera_info_.model;
        }
        return "DSLR / Mirrorless Camera Driver";
    }
    std::string get_driver_info() const override { return "AlpacaCore GPhoto Camera Driver"; }
    std::string get_driver_version() const override { return alpacacore::kVersion; }

    std::optional<std::string> get_device_sdk_version() const override {
        auto version = sdk_.get_gphoto_version();
        if (version.empty()) return std::nullopt;
        return "libgphoto2 " + version;
    }

    int get_interface_version() const override { return 4; }  // ICameraV4 (Platform 7)

    bool get_connected() const override { return util::LinkEpoch::is_open(link_.load()); }
    std::string get_link_fault() const override { return link_.reason(); }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_.consume_lost_at();
    }
    // The test seams, for seams_for_testing().
    GPhotoCameraSeams& seams() { return seams_; }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        // Decision 0016 rule 4 and driver-lifecycle #528: transition_mutex_ serialises every sync transition, so the
        // handshake and the close run with mutex_ released and getters answer meanwhile. No getter takes it.
        std::lock_guard<std::mutex> transition_lock(transition_mutex_);
        // Join the exposure body before mutex_ (decision 0020 rules 6 and 8): a disconnect always does, so the body
        // is gone before the close and a StartExposure in the gap raises NotConnected from the closed session. A
        // connect from disconnected does too: a camera that left the USB bus keeps its failed body and its message
        // until this reconnect clears them. libgphoto2 has no capture cancel, so the join waits for a native
        // capture to return, and for a stopped bulb or mirror lock-up body's brief wait for its discarded frame
        // (decision 0020 rule 5). transition_mutex_ keeps it apart from the connect's session_.open().
        if (connected && link_.is_open()) return;
        // A lost link may still be closing its handle on the watcher. Finish that close before reopening.
        usb_watch_.cancel_all_and_join();
        session_.disconnect_and_join();
        std::unique_lock<std::mutex> lock(mutex_);
        if (!connected && record_disconnect_if_connect_in_flight(link_.is_open())) {
            return;
        }
        if (connected && consume_pending_disconnect(link_.is_open())) {
            return;
        }
        if (connected == link_.is_open()) {
            // A Disconnect of a lost link closes nothing (the loss closed the handle) and clears the reason.
            if (!connected) link_.begin_disconnect();
            return;  // Idempotent (ASCOM)
        }

        auto& sdk = sdk_;
        // Set before mutex_ is released, so a name refresh can never slip between the unlock and the flag.
        // clear_in_flight is declared after lock so it is destroyed first: on a connect it clears the flag
        // while mutex_ is still held and after link_ is set, so a refresh never sees both false between.
        transition_in_flight_.store(true);
        struct ClearInFlight {
            std::atomic<bool>& flag;
            ~ClearInFlight() { flag.store(false); }
        } clear_in_flight{transition_in_flight_};

        if (connected) {
            // A new epoch first, the loss reason cleared with it; the relink consumes the loss stamp (decision 0009
            // rule 3). The link stays closed until publish_open() below.
            (void)link_.begin_connect();
            // The handshake lands in locals and is published under mutex_ at the end, so a failed connect publishes
            // nothing. link_ stays false throughout, so no operational member reaches the handle meanwhile.
            lock.unlock();
            auto cameras = sdk.enumerate_cameras();
            if (camera_index_ < 0 || camera_index_ >= static_cast<int>(cameras.size())) {
                throw AlpacaException(
                    "No DSLR / mirrorless camera found at this camera index (is it plugged in and powered on?)",
                    AlpacaError::NotConnected);
            }
            const auto& info = cameras[static_cast<std::size_t>(camera_index_)];
            auto usb_lost = sdk.make_usb_loss_check(info.port);
            int opened_handle = sdk.open_camera(info.model, info.port);
            WidgetConfig config;
            try {
                config = read_widget_config(sdk, opened_handle);
                if (usb_lost) {
                    usb_watch_.start([this, lost = std::move(usb_lost)](util::OperationContext& ctx) {
                        watch_idle_camera(ctx, lost);
                    });
                }
            } catch (const AlpacaException&) {
                sdk.close_camera(opened_handle);
                throw;
            } catch (const std::exception& e) {
                sdk.close_camera(opened_handle);
                throw AlpacaException(std::string("Failed to configure DSLR / mirrorless camera: ") + e.what(),
                                      AlpacaError::DriverException);
            }

            // Sensor geometry is the same for every camera of this model
            // (see the cache helpers above) -- a rig that has already primed
            // this exact model, ever, skips straight to it with no capture
            // and no added latency.
            const auto cached = load_cached_sensor_geometry(info.model);

            // The priming capture is a gp_camera_capture, which a body with mirror lock-up on
            // answers only after a 60 s timeout. Skip it: geometry is then learned from the first
            // real exposure, exactly as when priming fails. A failed MLU read skips too, since
            // priming is best-effort and the read says nothing about whether a capture would stall.
            bool skip_priming = true;
            if (!cached) {
                try {
                    skip_priming = mirror_lockup_on(opened_handle);
                } catch (const std::exception& e) {
                    ALPACA_LOG_DEBUG(kLogTag,
                                     "Mirror lock-up state unreadable at connect, skipping the priming capture: " +
                                         std::string(e.what()));
                }
            }

            lock.lock();
            handle_ = opened_handle;
            camera_info_ = info;
            camera_info_valid_ = true;
            pixel_size_um_ = lookup_known_pixel_size_um(info.model);
            apply_widget_config_locked(std::move(config));
            session_.open();

            // link_ is published last on every path (review PR #485): AsyncConnectable's pending-disconnect
            // contract reads link_==true as "this connect's work is done", and ensure_connected() keeps every
            // operational call off the handle until then.
            if (cached) {
                set_geometry_locked(cached->width, cached->height, cached->bayer_offset_x, cached->bayer_offset_y,
                                    cached->max_adu);
                link_.publish_open();
                return;
            }
            if (skip_priming) {
                ALPACA_LOG_DEBUG(kLogTag,
                                 "Skipping the sensor geometry priming capture (mirror lock-up on or unknown)");
                link_.publish_open();
                return;
            }

            // First time this model has ever connected on this rig: prime it
            // now, off mutex_ (it takes a real capture+download), so ASCOM
            // geometry properties are valid the moment Connected becomes
            // true instead of only after the caller's own first exposure.
            // Best-effort -- see prime_sensor_geometry_and_cache.
            lock.unlock();
            try {
                prime_sensor_geometry_and_cache(opened_handle, info.model);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN(kLogTag,
                                "Sensor geometry priming capture failed (will learn on first real "
                                "exposure instead): " +
                                    std::string(e.what()));
            }
            lock.lock();
            link_.publish_open();
            return;
        }

        // Disconnecting: publish disconnected before closing the SDK handle
        // so a racing operational call fails fast at its connection check
        // instead of hitting a just-closed camera (driver-lifecycle.instructions.md disconnect
        // rule). The exposure body is already joined and the session closed, so no exposure starts in the gap; the
        // close then runs with mutex_ released.
        // link_ was true, so handle_ is the open handle: the two change together under mutex_.
        const int close_handle = handle_;
        handle_ = -1;
        link_.begin_disconnect();
        lock.unlock();
        sdk.close_camera(close_handle);
    }

    // --- CameraDriver: sensor geometry ---
    //
    // Unlike SDK-enumerated CMOS cameras, libgphoto2 does not report sensor
    // dimensions, pixel pitch, or Bayer phase up front -- those are only
    // knowable once a RAW frame has actually been decoded. set_connected
    // resolves this at Connect time: from the on-disk per-model cache if
    // this exact camera model has connected here before, otherwise via a
    // one-time throwaway priming capture (see prime_sensor_geometry_and_cache
    // and the cache helpers near the top of this file). Every property below
    // that depends on geometry throws InvalidOperation ("not yet known") only
    // in the rare case that both of those failed (e.g. priming capture error)
    // -- it then falls back to the caller's own first real exposure, same as
    // other RAW-decoding ASCOM DSLR drivers (e.g. ASCOM.DSLR). See .github/instructions/gphoto.instructions.md
    // for the history of this tradeoff.

    int get_bayer_offset_x() const override { return geometry_value(&GPhotoCameraDriver::bayer_offset_x_); }

    int get_bayer_offset_y() const override { return geometry_value(&GPhotoCameraDriver::bayer_offset_y_); }

    int get_bin_x() const override {
        ensure_connected();
        return 1;
    }
    void set_bin_x(int bin_x) override { set_bin(bin_x); }
    int get_bin_y() const override {
        ensure_connected();
        return 1;
    }
    void set_bin_y(int bin_y) override { set_bin(bin_y); }

    CameraState get_camera_state() const override {
        ensure_connected();
        return session_.camera_state();
    }

    int get_camera_x_size() const override { return geometry_value(&GPhotoCameraDriver::camera_x_size_); }

    int get_camera_y_size() const override { return geometry_value(&GPhotoCameraDriver::camera_y_size_); }

    bool get_can_abort_exposure() const override { return true; }
    bool get_can_asymmetric_bin() const override { return false; }
    bool get_can_fast_readout() const override { return false; }
    bool get_can_get_cooler_power() const override { return false; }
    bool get_can_pulse_guide() const override { return false; }
    bool get_can_set_ccd_temperature() const override { return false; }
    bool get_can_stop_exposure() const override { return true; }

    double get_ccd_temperature() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        if (!sensor_temperature_.has_value()) {
            // Most DSLR RAW files (and Nikon's specifically) do not embed a
            // sensor-temperature tag; this only ever becomes available if
            // LibRaw finds one (observed mainly on Canon frames).
            throw AlpacaException("Sensor temperature not reported by this camera/frame",
                                  AlpacaError::PropertyNotImplemented);
        }
        return *sensor_temperature_;
    }

    // No gphoto2 camera has a cooler: CanGetCoolerPower and CanSetCCDTemperature are false, so the cooler
    // members raise PropertyNotImplemented (ICameraV4: "if not supported").
    bool get_cooler_on() const override {
        ensure_connected();
        throw AlpacaException("Cooler not supported", AlpacaError::PropertyNotImplemented);
    }
    void set_cooler_on(bool /*cooler_on*/) override {
        ensure_connected();
        throw AlpacaException("Cooler not supported", AlpacaError::PropertyNotImplemented);
    }

    double get_cooler_power() const override {
        ensure_connected();
        throw AlpacaException("Cooler not supported", AlpacaError::PropertyNotImplemented);
    }
    double get_electrons_per_adu() const override {
        ensure_connected();
        // libgphoto2 reports no e-/ADU, so there is no honest value (issue #1277).
        throw AlpacaException("ElectronsPerADU is not available for DSLR / mirrorless cameras",
                              AlpacaError::PropertyNotImplemented);
    }

    double get_exposure_max() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        // No hard ceiling exists once bulb mode is available; report a
        // generous practical cap rather than an unbounded value (ConformU
        // and most Alpaca clients expect a finite ExposureMax). Revisit
        // this constant if hardware validation shows a tighter camera-side
        // limit (e.g. a battery/thermal cutoff during long bulb captures).
        require_exposure_control_locked();
        return get_exposure_max_locked();
    }

    double get_exposure_min() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        require_exposure_control_locked();
        return min_native_shutter_seconds_;
    }

    double get_exposure_resolution() const override {
        ensure_connected();
        return 0.001;
    }

    bool get_fast_readout() const override {
        ensure_connected();
        throw AlpacaException("Fast readout not supported", AlpacaError::NotImplemented);
    }
    void set_fast_readout(bool) override {
        ensure_connected();
        throw AlpacaException("Fast readout not supported", AlpacaError::NotImplemented);
    }

    double get_full_well_capacity() const override {
        ensure_connected();
        // libgphoto2 reports no full well, so there is no honest value (issue #1277).
        throw AlpacaException("FullWellCapacity is not available for DSLR / mirrorless cameras",
                              AlpacaError::PropertyNotImplemented);
    }

    int get_gain() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        require_iso_supported_locked();
        return current_iso_index_;
    }

    void set_gain(int gain) override {
        // The connection check is with_handle's, under mutex_. The ISO write is an SDK call on the handle the exposure
        // body uses, and libgphoto2 serves one caller per handle (review PR #485 round 3). The session's settings lock
        // covers a start being reserved, Exposing, and a body that a stop or the watchdog ended but that is still
        // inside the SDK (libgphoto2 has no capture cancel), so the write never runs beside the body: it first waits
        // up to kBodyStopWait for such a body (decision 0020 rule 5), without mutex_, and is refused if the body
        // outlasts that. Checked under mutex_, the lock start_exposure reserves its start under (rule 9).
        (void)session_.wait_until_idle();
        with_handle([&](int handle) {
            require_iso_supported_locked();
            if (gain < 0 || gain >= static_cast<int>(iso_choices_.size())) {
                throw AlpacaException("Gain index out of range", AlpacaError::InvalidValue);
            }
            if (session_.settings_locked()) {
                throw AlpacaException("Cannot change ISO during an exposure", AlpacaError::InvalidOperation);
            }
            const std::string& choice = iso_choices_[static_cast<std::size_t>(gain)];
            sdk_.set_choice_value(handle, "iso", choice);
            current_iso_index_ = gain;
            return 0;
        });
    }

    // ASCOM's Gain interface has three mutually-exclusive modes: "Gain
    // Value" (GainMin/GainMax work, Gains throws), "Gain Index" (Gain/Gains
    // work, GainMin/GainMax throw), or "Gain Not Implemented" (all throw).
    // ISO here is a discrete Gains() list of the camera's real ISO choices,
    // not a continuous register, so this driver is in "Gain Index" mode --
    // unlike the other vendors here, which expose a true min/max range.
    int get_gain_max() const override {
        ensure_connected();
        throw AlpacaException("Gain range not supported; use Gains", AlpacaError::PropertyNotImplemented);
    }

    int get_gain_min() const override {
        ensure_connected();
        throw AlpacaException("Gain range not supported; use Gains", AlpacaError::PropertyNotImplemented);
    }

    std::vector<std::string> get_gains() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        require_iso_supported_locked();
        return iso_choices_;
    }

    bool get_has_shutter() const override {
        ensure_connected();
        return true;  // DSLRs have a real mechanical shutter
    }

    double get_heat_sink_temperature() const override { return get_ccd_temperature(); }

    ImageArray get_image_array() const override {
        ensure_connected();
        return *session_.image();
    }

    std::string get_image_array_variant() const override {
        ensure_connected();
        return "Int32";
    }

    bool get_image_ready() const override {
        ensure_connected();
        return session_.image_ready();
    }

    bool get_is_pulse_guiding() const override {
        ensure_connected();
        throw AlpacaException("Pulse guide not supported (no autoguider port on a DSLR / mirrorless camera)",
                              AlpacaError::PropertyNotImplemented);
    }

    double get_last_exposure_duration() const override {
        ensure_connected();
        return session_.last_exposure_duration();
    }

    std::chrono::system_clock::time_point get_last_exposure_start_time() const override {
        ensure_connected();
        return session_.last_exposure_start_time();
    }

    int get_max_adu() const override { return geometry_value(&GPhotoCameraDriver::max_adu_); }

    int get_max_bin_x() const override {
        ensure_connected();
        return 1;
    }
    int get_max_bin_y() const override {
        ensure_connected();
        return 1;
    }

    int get_num_x() const override { return roi_value(&GPhotoCameraDriver::num_x_); }
    void set_num_x(int num_x) override { set_roi_dimension_locked(&num_x_, num_x, util::check_frame_size); }

    int get_num_y() const override { return roi_value(&GPhotoCameraDriver::num_y_); }
    void set_num_y(int num_y) override { set_roi_dimension_locked(&num_y_, num_y, util::check_frame_size); }

    int get_offset() const override {
        ensure_connected();
        throw AlpacaException("Offset not supported", AlpacaError::NotImplemented);
    }
    void set_offset(int) override {
        ensure_connected();
        throw AlpacaException("Offset not supported", AlpacaError::NotImplemented);
    }
    int get_offset_max() const override {
        ensure_connected();
        throw AlpacaException("Offset not supported", AlpacaError::NotImplemented);
    }
    int get_offset_min() const override {
        ensure_connected();
        throw AlpacaException("Offset not supported", AlpacaError::NotImplemented);
    }
    std::vector<std::string> get_offsets() const override {
        ensure_connected();
        throw AlpacaException("Offset not supported", AlpacaError::PropertyNotImplemented);
    }

    double get_percent_completed() const override {
        ensure_connected();
        return session_.percent_completed();  // against the requested duration, from the shutter open
    }

    // 0.0 (ASCOM "unknown") unless this exact model is in the static
    // known_pixel_size_um_table above -- libgphoto2 has no protocol-level
    // pixel-pitch query and it can't be derived from a decoded RAW frame
    // either, unlike CameraXSize/YSize.
    double get_pixel_size_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        return pixel_size_um_;
    }
    double get_pixel_size_y() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        return pixel_size_um_;
    }

    int get_readout_mode() const override {
        ensure_connected();
        return 0;
    }
    void set_readout_mode(int mode) override {
        if (mode != 0) {
            throw AlpacaException("Invalid readout mode", AlpacaError::InvalidValue);
        }
        ensure_connected();
    }
    std::vector<std::string> get_readout_modes() const override {
        ensure_connected();
        return {"Normal"};
    }

    // libgphoto2 names the camera model, not the sensor part, and a model is not a sensor name (ICameraV4: "" if
    // unknown).
    std::string get_sensor_name() const override {
        ensure_connected();
        return {};
    }

    SensorType get_sensor_type() const override { return geometry_value(&GPhotoCameraDriver::sensor_type_); }

    double get_set_ccd_temperature() const override {
        ensure_connected();
        throw AlpacaException("Cooler not supported", AlpacaError::NotImplemented);
    }
    void set_set_ccd_temperature(double) override {
        ensure_connected();
        throw AlpacaException("Cooler not supported", AlpacaError::NotImplemented);
    }

    int get_start_x() const override { return roi_value(&GPhotoCameraDriver::start_x_); }
    void set_start_x(int start_x) override { set_roi_dimension_locked(&start_x_, start_x, util::check_frame_start); }

    int get_start_y() const override { return roi_value(&GPhotoCameraDriver::start_y_); }
    void set_start_y(int start_y) override { set_roi_dimension_locked(&start_y_, start_y, util::check_frame_start); }

    double get_sub_exposure_duration() const override {
        ensure_connected();
        throw AlpacaException("Sub-exposure duration not supported", AlpacaError::NotImplemented);
    }
    void set_sub_exposure_duration(double) override {
        ensure_connected();
        throw AlpacaException("Sub-exposure duration not supported", AlpacaError::NotImplemented);
    }

    // libgphoto2 has no capture-cancel primitive, so there is no SDK stop, and the body's own stop can outlast one poll
    // step: cancel() ends the exposure and returns without joining the body (decision 0020 rule 5, the ZWO pattern).
    // The body ends on its own thread. A bulb or mirror lock-up body sees the stop at its next event pump slice,
    // closes the shutter early (a mirror lock-up stop cuts the settle short and still fires the second press/release
    // pair, the mirror being up), then waits up to kAbortedBulbFileWait for the frame and discards it. A native
    // gp_camera_capture() returns after its shutter and download. StartExposure and a refused setting wait up to
    // kBodyStopWait for that body; a disconnect joins it. With nothing exposing it stops nothing: a Ready frame,
    // LastExposure* and a kept failure stay (rule 3).
    void abort_exposure() override {
        ensure_connected();
        // A StartExposure between its reservation and Exposing: the session records the abort and that start applies
        // it as it publishes, so no body runs (rule 9).
        if (session_.record_abort()) {
            return;
        }
        session_.cancel();
    }

    void pulse_guide(int, int) override {
        ensure_connected();
        throw AlpacaException("Pulse guide not supported (no autoguider port on a DSLR / mirrorless camera)",
                              AlpacaError::NotImplemented);
    }

    void start_exposure(double duration, bool light) override {
        (void)light;  // A DSLR's mechanical shutter always opens; dark frames require capping the lens.

        // #2259 canonical order (util/camera_frame_request.h), then GPhoto's static 3600 s cap (a vendor limit), all
        // before the connection check.
        util::check_exposure_duration(duration, kRequestTexts);
        if (duration > 3600.0) {
            throw AlpacaException("Exposure duration out of range", AlpacaError::InvalidValue);
        }

        int active_handle;
        std::string shutter_choice;
        std::string shutter_widget_name;
        double actual_duration;
        bool use_bulb;
        bool use_mlu;
        std::chrono::nanoseconds margin;
        // Decision 0020 rule 9: reserved under mutex_ first, so an ISO or ROI write cannot slip in before
        // session_.start() publishes Exposing, a closed session raises NotConnected (rule 8), and an AbortExposure
        // that arrives during the wait below is recorded, not lost. A refused or throwing start releases it.
        util::CaptureReservation reservation;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            validate_exposure_locked(duration);
            reservation = session_.reserve();
            stop_requested_.store(false);  // a StopExposure from here on is meant for this exposure
        }
        // An aborted body still in libgphoto2 (rule 5), waited for without mutex_ (rule 6), the reservation held.
        const bool idle = session_.wait_until_idle();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // A disconnect during the wait dropped the reservation (rule 8); its join keeps the session busy, so this
            // comes before the body check below.
            if (!session_.starting()) {
                throw AlpacaException("Camera not connected", AlpacaError::NotConnected);
            }
            ensure_connected();
            // The mirror lock-up read below is an SDK call, and libgphoto2 serves one caller per handle: a body that
            // the watchdog failed, or that an abort cancelled, can still be inside it past kBodyStopWait (there is no
            // capture cancel), so the start is refused rather than read beside it. A body that has published its
            // frame makes no more SDK calls, and session_.start() waits for it to return.
            if (!idle && (session_.failure() || !session_.image_ready())) {
                throw AlpacaException("GPhoto: an exposure is in progress or still finishing; try again",
                                      AlpacaError::InvalidOperation);
            }
            active_handle = handle_;
            // Follow the camera's own mirror lock-up menu setting; the driver never writes it. With it on, the
            // body answers gp_camera_capture only after a 60 s timeout, so the shutter is fired with two
            // eosremoterelease press/release pairs (mlu_capture_with_abort). A body that cannot do that must
            // fail here, before the exposure starts, rather than stall.
            try {
                use_mlu = mirror_lockup_on(active_handle);
            } catch (const GPhotoDeviceGoneException& e) {
                // Same teardown as an exposure body that finds the camera gone (#1064): report disconnected so the
                // client reconnects, instead of leaving Connected true on a dead handle.
                if (mark_device_gone_locked(active_handle, e.what())) close_lost_camera(active_handle);
                throw AlpacaException(std::string("Camera is no longer connected: ") + e.what(),
                                      AlpacaError::NotConnected);
            }
            if (use_mlu && !remote_release_pair_.has_value()) {
                throw AlpacaException(
                    "Mirror lock-up is on in the camera, but this camera has no eosremoterelease press/release "
                    "control, so an exposure cannot be fired. Turn mirror lock-up off in the camera menu.",
                    AlpacaError::InvalidOperation);
            }
            // A body in B mode lists only "bulb" for its shutter speed, so there is no native
            // speed to fall back on: every duration takes the bulb path.
            use_bulb = has_bulb_ && ((native_shutter_choices_.empty() && to_lower(bulb_choice_) == "bulb") ||
                                     duration > max_native_shutter_seconds_ + 1e-9);
            actual_duration = duration;
            if (use_bulb) {
                shutter_choice = bulb_choice_;
            } else {
                const auto selected = nearest_shutter_choice_locked(duration);
                shutter_choice = selected.first;
                actual_duration = selected.second;
            }
            // In B mode the body owns the shutter and refuses a shutterspeed write ("I/O in progress");
            // the press/release pair alone drives the exposure.
            if (native_shutter_choices_.empty() && !remote_press_choice_.empty()) {
                shutter_choice.clear();
            }
            shutter_widget_name = shutter_widget_name_;

            // The watchdog margin over the requested duration (decision 0020 rule 4, #1979): USB transfer of a
            // 20+MB RAW file plus libgphoto2/PTP overhead. A bulb capture also gets the whole window
            // bulb_capture_with_abort may spend waiting for the frame after the shutter closes, so the watchdog
            // never fails the exposure while that wait is still legitimately running. A mirror lock-up exposure
            // waits for its frame the same way (it has no gp_camera_capture to return it) and also spends the
            // settle between its two presses.
            margin = kWatchdogMargin;
            if (use_bulb || use_mlu) {
                margin += bulb_file_wait_for(duration);
            }
            if (use_mlu) {
                margin += options_.mirror_lockup_settle;
            }
        }

        // With no driver mutex held (decision 0020 rule 6). A start the session refuses (closed by a disconnect,
        // or the previous body still finishing past kStartTimeout) runs no body. PercentCompleted runs against the
        // requested duration; LastExposureDuration is the actual one the body reports (rule 7).
        if (session_.start(
                std::move(reservation), duration,
                [this, active_handle, shutter_choice, shutter_widget_name, use_bulb, use_mlu, duration,
                 actual_duration](util::CaptureControl& c) {
                    run_exposure(c, active_handle, shutter_choice, shutter_widget_name, use_bulb, use_mlu, duration,
                                 actual_duration);
                },
                margin)) {
            ALPACA_LOG_DEBUG(kLogTag, "StartExposure ended by an AbortExposure that arrived while it started");
        }
    }

    // ASCOM: ends the exposure early and reads the frame out (#4175). A bulb hold, mirror lock-up included, closes the
    // shutter at its next event pump slice, and its frame is downloaded and published with the time held as
    // LastExposureDuration. libgphoto2 cannot end a native gp_camera_capture() early, so an exposure at a native
    // shutter speed (30 s at most) runs to its end and publishes its frame. Ignored when nothing is exposing, and once
    // the shutter has closed.
    void stop_exposure() override {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        // starting() first: a start leaves its reservation and publishes Exposing in one step.
        if (session_.starting() || session_.camera_state() != CameraState::Idle) {
            stop_requested_.store(true);
        }
    }

private:
    int device_number_;
    GPhotoCameraSeams seams_;  // test seams, bound in the constructor; empty in production
    int camera_index_;
    int handle_{-1};
    GPhotoSDK& sdk_;
    RawDecoder& decoder_;
    util::TaskClock& clock_;
    const GPhotoOptions options_;

    mutable std::mutex mutex_;
    // A StopExposure arrived for the exposure that is starting or running (#4175). Written under mutex_, cleared as a
    // start is reserved, read by the body's hold.
    std::atomic<bool> stop_requested_{false};
    // Connected, the loss reason and the loss stamp as one value (decision 0009, issue #3254).
    util::LostLinkLatch link_;
    // Serialises sync set_connected() calls; taken first, never by a getter (driver-lifecycle #528).
    std::mutex transition_mutex_;
    // True while set_connected runs its SDK handshake or close with mutex_ released.
    std::atomic<bool> transition_in_flight_{false};

    GPhotoCameraInfo camera_info_{};
    bool camera_info_valid_{false};
    double pixel_size_um_{0.0};  // 0.0 = unknown; see known_pixel_size_um_table above

    // What read_widget_config learns from the widgets; one field per widget cache member below.
    struct WidgetConfig {
        std::vector<std::string> iso_choices;
        int current_iso_index{0};
        bool has_bulb{false};
        std::string remote_press_choice;
        std::string remote_release_choice;
        std::optional<std::pair<std::string, std::string>> remote_release_pair;
        std::string bulb_choice;
        std::vector<std::pair<std::string, double>> native_shutter_choices;
        std::string shutter_widget_name{"shutterspeed2"};
        double min_native_shutter_seconds{0.001};
        double max_native_shutter_seconds{30.0};
        std::optional<std::string> format_widget_name;
        std::optional<std::string> raw_format_choice;
    };

    // Widget capability caches, read at connect (read_widget_config) and published under mutex_.
    std::vector<std::string> iso_choices_;
    int current_iso_index_{0};
    bool has_bulb_{false};  // long exposure available: a "bulb" toggle, or both eosremoterelease choices
    // Canon bodies have no "bulb" widget; bulb is the shutter-speed "bulb" choice held open by writing
    // eosremoterelease (issue #640). Both are picked by name at connect, never by index; empty without the pair.
    std::string remote_press_choice_;
    std::string remote_release_choice_;
    // The eosremoterelease (press, release) pair, found whenever the widget has one, whatever the mode dial says.
    // Mirror lock-up fires the shutter with it. Unlike remote_press_choice_ it does not mean bulb is available.
    std::optional<std::pair<std::string, std::string>> remote_release_pair_;
    std::string bulb_choice_;  // shutter-speed choice string selecting bulb mode
    std::vector<std::pair<std::string, double>> native_shutter_choices_;  // sorted ascending by seconds
    std::string shutter_widget_name_{"shutterspeed2"};  // whichever of the fallback names was found at connect
    double min_native_shutter_seconds_{0.001};
    double max_native_shutter_seconds_{30.0};
    std::optional<std::string> format_widget_name_;
    std::optional<std::string> raw_format_choice_;

    // Sensor geometry -- unknown until the first successful exposure (see
    // the class-level comment on get_bayer_offset_x above).
    bool geometry_known_{false};
    int camera_x_size_{0};
    int camera_y_size_{0};
    int bayer_offset_x_{0};
    int bayer_offset_y_{0};
    int max_adu_{65535};
    SensorType sensor_type_{SensorType::RGGB};

    std::optional<int> num_x_;
    std::optional<int> num_y_;
    std::optional<int> start_x_;
    std::optional<int> start_y_;

    std::optional<double> sensor_temperature_;

    // The watchdog margin over the requested duration; a bulb or mirror lock-up exposure adds its file wait and
    // settle per start (start_exposure).
    static constexpr std::chrono::seconds kWatchdogMargin{60};
    // The session's start bound (decision 0020 rules 2 and 5): how long StartExposure and a setting refused while the
    // session is busy wait for a body an abort cancelled. A native gp_camera_capture runs to the end of its shutter
    // (30 s, the longest native speed of every body tested) plus the RAW download; a stopped bulb or mirror lock-up
    // body sends its close and waits up to kAbortedBulbFileWait (15 s) for the discarded frame. Not measured on a
    // rig (#3331); a body that outlasts it is refused with InvalidOperation.
    static constexpr std::chrono::milliseconds kBodyStopWait{40000};
    util::OperationGeneration usb_generation_;
    util::AsyncOperation usb_watch_{"GPhoto USB", usb_generation_, clock_};
    // The exposure: state, frame, LastExposure*, watchdog and kept failure (decision 0020). Its mutex is a leaf under
    // mutex_. Declared last, so it is destroyed first; the destructor has already joined its body.
    util::CaptureSession session_;

    void ensure_connected() const {
        if (!link_.is_open()) {
            link_.throw_not_connected("Camera not connected");
        }
    }

    // Holds mutex_ across the whole SDK call, not just the handle copy --
    // review PR #485: a "copy the handle out, then call the SDK" helper
    // (the previous handle_value()) is a use-after-close trap, since a
    // concurrent set_connected(false) can close the handle in the window
    // between the copy and the unlocked SDK call. Same pattern as
    // ToupTek's with_handle(), the project's reference for this.
    template <typename Fn>
    auto with_handle(Fn&& fn) const -> decltype(fn(0)) {
        std::lock_guard<std::mutex> lock(mutex_);
        // Under mutex_, so a disconnect cannot land between the check and the call. link_ (not just handle_)
        // keeps the call off the handle while a connect is still priming it.
        if (!link_.is_open() || handle_ < 0) {
            link_.throw_not_connected("Camera not connected");
        }
        return fn(handle_);
    }

    [[noreturn]] static void throw_geometry_unknown() {
        throw AlpacaException("Sensor geometry not yet known -- take one exposure first",
                              AlpacaError::InvalidOperation);
    }

    // A sensor fact: NotConnected first (#1919), then InvalidOperation until a frame, the cache or the priming capture
    // gave the geometry. Never a placeholder.
    template <typename T>
    T geometry_value(T GPhotoCameraDriver::*member) const {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        if (!geometry_known_) throw_geometry_unknown();
        return this->*member;
    }

    // One side of the subframe: what the client set, also before the geometry is known, else the sensor's.
    int roi_value(std::optional<int> GPhotoCameraDriver::*side) const {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        const std::optional<int>& value = this->*side;
        if (!value) throw_geometry_unknown();
        return *value;
    }

    void require_iso_supported_locked() const {
        if (iso_choices_.empty()) {
            throw AlpacaException("ISO control not exposed by this camera", AlpacaError::NotImplemented);
        }
    }

    // The DSLR's one bin is known without the camera, so both value checks come before the connection check. Bin 1
    // changes nothing, but a disconnected camera still refuses it (#4019). Then the exposing check (#2259 step 4).
    void set_bin(int value) {
        util::check_bin(value, kRequestTexts);
        util::check_bin_supported(value, kDslrBins, kRequestTexts);
        ensure_connected();
        (void)session_.wait_until_idle();  // an aborted body (rule 5); refused below if it outlasts kBodyStopWait
        std::lock_guard<std::mutex> lock(mutex_);
        session_.ensure_settings_unlocked();
    }

    // What the camera lists can depend on its mode dial (a list with only "auto"), and the lists are read at connect:
    // without a shutter speed or bulb no exposure can be timed and there is no limit to report.
    void require_exposure_control_locked() const {
        if (native_shutter_choices_.empty() && !has_bulb_) {
            throw AlpacaException(
                "The camera offers no shutter speed and no bulb in its current mode. Set its mode dial to M, then "
                "disconnect and connect again.",
                AlpacaError::InvalidOperation);
        }
    }

    double get_exposure_max_locked() const { return has_bulb_ ? 3600.0 : max_native_shutter_seconds_; }

    // ExposureMax stays GPhoto's own check (vendor reason): the duration maps to the nearest shutter speed, not to
    // microseconds. The frame is checked once the sensor size is known (the priming capture or a first exposure).
    void validate_exposure_locked(double duration) const {
        ensure_connected();
        require_exposure_control_locked();
        if (duration > get_exposure_max_locked()) {
            throw AlpacaException("Exposure duration out of range", AlpacaError::InvalidValue);
        }
        if (geometry_known_) {
            util::check_frame_on_sensor(util::CameraFrame{1, 1, num_x_.value_or(0), num_y_.value_or(0),
                                                          start_x_.value_or(0), start_y_.value_or(0)},
                                        camera_x_size_, camera_y_size_, kRequestTexts);
        }
    }

    std::pair<std::string, double> nearest_shutter_choice_locked(double duration) const {
        if (native_shutter_choices_.empty()) {
            throw AlpacaException(
                "The camera offers no shutter speed in its current mode, so it takes only bulb exposures over 30 s. "
                "Set its mode dial to M, then disconnect and connect again.",
                AlpacaError::InvalidOperation);
        }
        const auto* best = &native_shutter_choices_.front();
        double best_diff = std::abs(best->second - duration);
        for (const auto& entry : native_shutter_choices_) {
            double diff = std::abs(entry.second - duration);
            if (diff < best_diff) {
                best = &entry;
                best_diff = diff;
            }
        }
        return *best;
    }

    // #2259 canonical order: the static value check (util/camera_frame_request.h, check_frame_size for NumX/NumY,
    // check_frame_start for StartX/StartY) precedes the connection check, and the exposing check follows it, under the
    // mutex_ start_exposure reserves its start under (decision 0020 rule 9). The sensor bound stays at StartExposure.
    void set_roi_dimension_locked(std::optional<int>* field, int value,
                                  void (*check)(int, const util::CameraRequestTexts&)) {
        check(value, kRequestTexts);
        ensure_connected();
        (void)session_.wait_until_idle();  // an aborted body (rule 5); refused below if it outlasts kBodyStopWait
        std::lock_guard<std::mutex> lock(mutex_);
        session_.ensure_settings_unlocked();
        *field = value;
    }

    void preload_camera_info_locked() {
        std::lock_guard<std::mutex> lock(mutex_);
        try {
            auto cameras = sdk_.enumerate_cameras();
            if (camera_index_ >= 0 && camera_index_ < static_cast<int>(cameras.size())) {
                camera_info_ = cameras[static_cast<std::size_t>(camera_index_)];
                camera_info_valid_ = true;
            }
        } catch (const std::exception& e) {
            ALPACA_LOG_DEBUG(kLogTag, "Unable to preload camera info: " + std::string(e.what()));
        }
    }

    // Keep the model of a lost camera until the client's next transition. Its handle may still be closing
    // on the USB watcher, and enumeration could now find a different camera at the same index.
    bool can_refresh_camera_info() const {
        return !link_.is_open() && !transition_in_flight_.load() && link_.reason().empty();
    }

    // Re-check under mutex_ so enumeration overlapping a connect cannot overwrite its model (decision 0016).
    void refresh_cached_camera_info_if_needed() {
        if (!can_refresh_camera_info()) return;
        try {
            auto cameras = sdk_.enumerate_cameras();
            std::lock_guard<std::mutex> lock(mutex_);
            if (!can_refresh_camera_info()) return;
            if (camera_index_ >= 0 && camera_index_ < static_cast<int>(cameras.size())) {
                camera_info_ = cameras[static_cast<std::size_t>(camera_index_)];
                camera_info_valid_ = true;
            }
        } catch (const std::exception& e) {
            ALPACA_LOG_DEBUG(kLogTag, "Unable to refresh camera info: " + std::string(e.what()));
        }
    }

    // Reads widget capabilities from the freshly opened camera into a WidgetConfig, touching no driver state, so
    // the connect runs it with mutex_ released; apply_widget_config_locked publishes the result.
    WidgetConfig read_widget_config(GPhotoSDK& sdk, int handle) {
        WidgetConfig c;
        if (sdk.has_widget(handle, "iso")) {
            c.iso_choices = sdk.get_choices(handle, "iso");
            std::string current = sdk.get_choice_value(handle, "iso");
            auto it = std::find(c.iso_choices.begin(), c.iso_choices.end(), current);
            if (it != c.iso_choices.end()) {
                c.current_iso_index = static_cast<int>(std::distance(c.iso_choices.begin(), it));
            }
        }

        const char* shutter_widget_names[] = {"shutterspeed2", "shutterspeed", "eos-shutterspeed"};
        for (const char* name : shutter_widget_names) {
            if (!sdk.has_widget(handle, name)) continue;
            c.shutter_widget_name = name;
            for (const auto& choice : sdk.get_choices(handle, name)) {
                auto seconds = parse_shutter_speed_seconds(choice);
                if (!seconds.has_value()) {
                    // A "bulb"/fraction-sentinel entry in the shutter-speed
                    // choice list: remember it so run_exposure can prime the
                    // dial into bulb mode before driving the toggle below.
                    // Prefer a literal "bulb" over other unparseable labels such as
                    // "auto" (Canon shutter value 0), which does not hold the shutter.
                    if (c.bulb_choice.empty() || to_lower(choice) == "bulb") c.bulb_choice = choice;
                    continue;
                }
                c.native_shutter_choices.emplace_back(choice, *seconds);
            }
            break;
        }
        // Two ways to hold the shutter open (see bulb_capture_with_abort): the
        // standalone "bulb" toggle (Nikon), or on Canon bodies, which have no
        // such widget, the eosremoterelease press/release pair together with
        // the shutter-speed "bulb" choice. Without either, ExposureMax stays
        // capped at the longest native shutter speed. The pair is also kept in
        // remote_release_pair_ whatever the mode dial says, because mirror
        // lock-up fires the shutter with it (mlu_capture_with_abort).
        c.has_bulb = sdk.has_widget(handle, "bulb");
        // The pair is looked up whenever the widget exists, even beside a "bulb" toggle: mirror lock-up needs it
        // to fire the shutter whatever the bulb path is.
        if (sdk.has_widget(handle, "eosremoterelease")) {
            const auto remote_choices = sdk.get_choices(handle, "eosremoterelease");
            const auto has = [&](const char* choice) {
                return std::find(remote_choices.begin(), remote_choices.end(), choice) != remote_choices.end();
            };
            // The pair is chosen as a unit: both are remotereleaseon(3, 1) then remotereleaseoff(3).
            // libgphoto2 2.5.34 renamed the choices; its "Release Full" is remotereleaseoff(2), which
            // leaves the half press held, so it only pairs with the 2.5.31 "Press Full".
            static constexpr std::pair<const char*, const char*> kRemoteReleasePairs[] = {
                {"Press Full MF", "Release"},    // libgphoto2 2.5.34 and later
                {"Press Full", "Release Full"},  // libgphoto2 2.5.33 and earlier
            };
            for (const auto& [press, release] : kRemoteReleasePairs) {
                if (has(press) && has(release)) {
                    c.remote_release_pair = std::make_pair(std::string(press), std::string(release));
                    break;
                }
            }
            // Bulb on a Canon body is the shutter-speed "bulb" choice held open by that pair.
            if (!c.has_bulb && c.remote_release_pair.has_value() && to_lower(c.bulb_choice) == "bulb") {
                c.remote_press_choice = c.remote_release_pair->first;
                c.remote_release_choice = c.remote_release_pair->second;
                c.has_bulb = true;
            }
        }
        if (!c.has_bulb) {
            c.bulb_choice.clear();
        }
        std::sort(c.native_shutter_choices.begin(), c.native_shutter_choices.end(),
                  [](const auto& a, const auto& b) { return a.second < b.second; });
        if (!c.native_shutter_choices.empty()) {
            c.min_native_shutter_seconds = c.native_shutter_choices.front().second;
            c.max_native_shutter_seconds = c.native_shutter_choices.back().second;
        }

        const char* format_widget_names[] = {"imageformat", "imagequality"};
        for (const char* name : format_widget_names) {
            if (!sdk.has_widget(handle, name)) continue;
            auto choices = sdk.get_choices(handle, name);
            auto raw_choice = pick_raw_format_choice(choices);
            if (raw_choice.has_value()) {
                c.format_widget_name = name;
                c.raw_format_choice = raw_choice;
                sdk.set_choice_value(handle, name, *raw_choice);
                break;
            }
        }
        if (!c.raw_format_choice.has_value()) {
            ALPACA_LOG_WARN(kLogTag,
                            "No RAW image-quality choice found on this camera; captures will fail to "
                            "decode unless the camera's current format is already RAW.");
        }

        apply_long_exposure_nr(sdk, handle);
        return c;
    }

    // Requires mutex_ held. Publishes what read_widget_config learned and resets the geometry.
    void apply_widget_config_locked(WidgetConfig&& c) {
        iso_choices_ = std::move(c.iso_choices);
        current_iso_index_ = c.current_iso_index;
        has_bulb_ = c.has_bulb;
        remote_press_choice_ = std::move(c.remote_press_choice);
        remote_release_choice_ = std::move(c.remote_release_choice);
        remote_release_pair_ = std::move(c.remote_release_pair);
        bulb_choice_ = std::move(c.bulb_choice);
        native_shutter_choices_ = std::move(c.native_shutter_choices);
        shutter_widget_name_ = std::move(c.shutter_widget_name);
        min_native_shutter_seconds_ = c.min_native_shutter_seconds;
        max_native_shutter_seconds_ = c.max_native_shutter_seconds;
        format_widget_name_ = std::move(c.format_widget_name);
        raw_format_choice_ = std::move(c.raw_format_choice);

        // Geometry (sensor size, Bayer phase, max ADU) is not knowable until
        // a frame has actually been decoded -- reset here so a reconnect
        // never serves stale dimensions from a previous camera. set_connected
        // repopulates it right after this, from the on-disk cache or (first
        // time this model has ever been seen) a priming capture.
        geometry_known_ = false;
        num_x_.reset();
        num_y_.reset();
        start_x_.reset();
        start_y_.reset();
        sensor_temperature_.reset();
    }

    // Called once, without mutex_ held, right after a brand-new camera model
    // (never before cached on this rig) finishes connecting. Takes one
    // throwaway capture purely to learn geometry via libraw, discards the
    // pixel data (never touches the exposure session -- this must not
    // look like a real exposure to the ASCOM client), and persists the
    // result so this cost is never paid again for this model. Best-effort:
    // on any failure, geometry simply stays unknown until the caller's own
    // first real exposure, exactly like before this existed.
    void prime_sensor_geometry_and_cache(int handle, const std::string& model) {
        auto& sdk = sdk_;
        std::string shutter_choice;
        std::string widget_name;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!native_shutter_choices_.empty()) {
                // Fastest native shutter speed: this capture only exists to
                // read the frame's dimensions, not to gather light.
                shutter_choice = native_shutter_choices_.front().first;
                widget_name = shutter_widget_name_;
            }
        }
        if (!shutter_choice.empty()) {
            sdk.set_choice_value(handle, widget_name, shutter_choice);
        }

        GPhotoCaptureResult capture = sdk.capture_and_download(handle);
        DecodedFrame decoded = decoder_.decode(capture.data);

        {
            std::lock_guard<std::mutex> lock(mutex_);
            set_geometry_locked(decoded.width, decoded.height, decoded.bayer_offset_x, decoded.bayer_offset_y,
                                decoded.max_adu, decoded.sensor_type);
        }
        store_cached_sensor_geometry(model, cached_geometry_of(decoded));
    }

    // The snapshot belongs to this connect. The watcher starts before priming, but the link opens only
    // afterwards. Every disconnect and relink joins the watcher before it can replace the handle.
    void watch_idle_camera(util::OperationContext& ctx, const std::function<bool()>& lost) {
        while (ctx.wait_for(std::chrono::seconds(1))) {
            if (!link_.is_open() || session_.settings_locked()) continue;
            try {
                if (!lost()) continue;  // sysfs only, with no driver lock held
            } catch (const std::exception&) {
                continue;  // an unreadable record is no evidence of a loss
            }

            std::unique_lock<std::mutex> lock(mutex_);
            // A start may have reserved the handle while the check ran. It owns the camera until the
            // last SDK call returns, even when an abort has already ended the exposure for its client.
            if (session_.settings_locked()) continue;
            const int handle = handle_;
            if (!mark_device_gone_locked(handle, "Camera left USB since it was connected")) return;
            lock.unlock();
            close_lost_camera(handle);
            return;
        }
    }

    // Requires mutex_. Claim the close once, together with the loss reason and stamp (decision 0009).
    // No watcher or exposure body outlives its link. Each transition joins both before a new open.
    bool mark_device_gone_locked(int handle, const std::string& reason) {
        if (handle_ != handle || !link_.mark_lost(link_.load(), reason, clock_.now())) return false;
        handle_ = -1;
        usb_watch_.cancel();
        ALPACA_LOG_WARN(kLogTag, "Camera lost: " + reason);
        return true;
    }

    void close_lost_camera(int handle) {
        try {
            sdk_.close_camera(handle);
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the device is gone
            // The handle belongs to a device that is gone; a close failure adds nothing the caller can act on.
        }
    }

    // The exposure body, on the session's thread (decision 0020). It keeps the SDK sequence: the shutter choice write,
    // the native, bulb or mirror lock-up capture, the decode. A stop (AbortExposure, a disconnect, the watchdog) shows
    // as c.stop_reason(): the bulb pumps see it at their CaptureControl::wait_for on every pass (decision 0020 rule
    // 4), and a native capture_and_download, which libgphoto2 cannot cancel, returns first (rule 5: AbortExposure
    // cancels without joining). A stopped body publishes nothing and its failure is not a failure. LastExposureDuration
    // is the actual length (rule 7): the native shutter speed set, or the held open-to-close time on the task clock for
    // a bulb or mirror lock-up hold.
    void run_exposure(util::CaptureControl& c, int handle, const std::string& shutter_choice,
                      const std::string& shutter_widget_name, bool use_bulb, bool use_mlu, double duration,
                      double actual_duration) {
        auto& sdk = sdk_;
        try {
            if (!shutter_choice.empty() && !shutter_widget_name.empty()) {
                sdk.set_choice_value(handle, shutter_widget_name, shutter_choice);
            }

            GPhotoCaptureResult capture;
            double exposed = actual_duration;
            if (use_mlu) {
                capture = mlu_capture_with_abort(c, handle, duration, use_bulb, exposed);
            } else if (use_bulb) {
                capture = bulb_capture_with_abort(c, handle, duration, exposed);
            } else {
                // Host trigger-call boundary, not a measured photon edge; the camera clock's EXIF time is not UTC.
                c.exposure_started();
                capture = sdk.capture_and_download(handle);
            }
            if (stopped(c)) {
                return;  // stopped while the (uncancellable) capture was in flight: discard the late frame
            }

            DecodedFrame decoded = decoder_.decode(capture.data);
            if (stopped(c)) {
                return;  // stopped while the frame decoded: nothing is applied or published
            }
            ImageArray image;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                image = apply_decoded_frame_locked(decoded);
            }
            // False when a stop or the watchdog landed since the check: the frame is dropped, and the geometry just
            // applied is sensor fact and stays.
            (void)c.image_ready(std::make_shared<const ImageArray>(std::move(image)), exposed);
            seams_.frame_published();  // test seam: the body returns after this
        } catch (const std::exception& e) {
            if (stopped(c)) {
                return;  // a stop in progress is not a failure (the abort's own close may raise, #1064)
            }
            ALPACA_LOG_WARN(kLogTag, "Exposure failed: " + std::string(e.what()));
            // A camera that left the USB bus (auto power-off) is also reported disconnected, so the client
            // reconnects; reconnecting enumerates the camera again. The session keeps the message below.
            if (dynamic_cast<const GPhotoDeviceGoneException*>(&e) != nullptr) {
                std::lock_guard<std::mutex> lock(mutex_);
                if (mark_device_gone_locked(handle, e.what())) close_lost_camera(handle);
            }
            throw AlpacaException("Exposure failed: " + std::string(e.what()), AlpacaError::DriverException);
        }
    }

    static bool stopped(const util::CaptureControl& c) { return c.stop_reason() != util::StopReason::None; }

    // How long to keep polling for the frame after a bulb (or mirror lock-up) shutter closes. A
    // body with long-exposure noise reduction on holds the file for a second
    // exposure-length (the dark frame) before posting it, so the window
    // scales with the exposure rather than being a fixed few seconds; the
    // constant margin covers the RAW write and the USB download on top.
    static std::chrono::steady_clock::duration bulb_file_wait_for(double duration_s) {
        return std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                   std::chrono::duration<double>(duration_s)) +
               std::chrono::seconds(30);
    }

    // After an abort the frame is still polled for -- briefly -- so the
    // aborted file is consumed and deleted rather than left queued for the
    // next exposure to mistake for its own (a body posts it a second or two
    // after the close). run_exposure() discards whatever arrives.
    static constexpr auto kAbortedBulbFileWait = std::chrono::seconds(15);

    // Pumps the camera's event queue in short slices for `duration_s` on the TaskClock, or until the body is stopped.
    // The slices (instead of a sleep) keep a Nikon body seeing the host poll for the whole bulb exposure the way the
    // gphoto2 CLI's --wait-event does between bulb=1 and bulb=0 (issue #569), and let a stop (AbortExposure,
    // StopExposure, a disconnect, the watchdog) end the hold well before the requested time. Each slice is the poll
    // step, and every pass goes through a zero CaptureControl::wait_for, which applies the watchdog deadline
    // (decision 0020 rule 4, as the SVBONY camera's read loop). The hold calls into the
    // SDK, so unlike the sleep it replaced it can throw. A throw that skipped the close would leave the shutter open,
    // the exact wedge issue #569 is about, so `close` runs on every way out of the hold and the original failure is
    // rethrown afterwards.
    // `stoppable` holds, those with the shutter open, also end at a StopExposure, which keeps the frame (#4175).
    void hold_with_events(util::CaptureControl& c, int handle, std::chrono::steady_clock::duration duration,
                          bool stoppable, const std::function<void()>& close) {
        constexpr auto kHoldSlice = std::chrono::milliseconds(100);
        const auto hold_deadline = clock_.now() + duration;
        try {
            while (true) {
                const auto now = clock_.now();
                if (now >= hold_deadline || !c.wait_for(std::chrono::nanoseconds::zero())) break;
                if (stoppable && stop_requested_.load()) break;
                const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(hold_deadline - now);
                sdk_.drain_events(handle, std::min(remaining, std::chrono::milliseconds(kHoldSlice)));
            }
        } catch (...) {
            try {
                close();
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN(kLogTag, "Shutter close after a failed hold also failed: " + std::string(e.what()));
            }
            throw;
        }
        close();
    }

    // Sends a shutter-open command. One that throws may still have reached the camera (a lost reply), so `close` goes
    // out before the failure is rethrown: the shutter is never left open.
    static void open_or_close(const std::function<void()>& open, const std::function<void()>& close) {
        try {
            open();
        } catch (...) {
            try {
                close();
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN(kLogTag, "Shutter close after a failed open also failed: " + std::string(e.what()));
            }
            throw;
        }
    }

    // After the shutter closes, polls for the frame in slices up to bulb_file_wait_for(duration_s). Every pass goes
    // through a zero CaptureControl::wait_for (decision 0020 rule 4): once it is false (a stop, or the watchdog
    // deadline) only the short aborted window is left, to consume the discarded frame.
    GPhotoCaptureResult wait_for_bulb_file(util::CaptureControl& c, int handle, double duration_s,
                                           const char* what = "Bulb capture") {
        auto& sdk = sdk_;
        using clock = util::TaskClock::clock;
        constexpr auto kFilePollSlice = std::chrono::seconds(1);

        bool aborted = !c.wait_for(std::chrono::nanoseconds::zero());
        auto file_deadline =
            clock_.now() + (aborted ? clock::duration(kAbortedBulbFileWait) : bulb_file_wait_for(duration_s));
        while (true) {
            const auto now = clock_.now();
            if (now >= file_deadline) break;
            if (!aborted && !c.wait_for(std::chrono::nanoseconds::zero())) {
                aborted = true;
                file_deadline = std::min(file_deadline, now + clock::duration(kAbortedBulbFileWait));
            }
            const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(file_deadline - now);
            auto frame =
                sdk.poll_bulb_file_and_download(handle, std::min(remaining, std::chrono::milliseconds(kFilePollSlice)));
            if (frame.has_value()) {
                return std::move(*frame);
            }
        }
        throw AlpacaException(
            std::string(what) + ": no file-added event from camera within " +
                std::to_string(std::chrono::duration_cast<std::chrono::seconds>(
                                   aborted ? clock::duration(kAbortedBulbFileWait) : bulb_file_wait_for(duration_s))
                                   .count()) +
                " s of closing the shutter (is long-exposure noise reduction on?)",
            AlpacaError::DriverException);
    }

    // Bulb capture that an abort or a StopExposure ends early: open the shutter, hold_with_events() for the exposure,
    // close it, then wait_for_bulb_file().
    GPhotoCaptureResult bulb_capture_with_abort(util::CaptureControl& c, int handle, double duration_s,
                                                double& held_s) {
        auto& sdk = sdk_;
        using clock = util::TaskClock::clock;

        // Nikon: the "bulb" toggle. Canon: eosremoterelease Press Full / Release Full.
        const bool use_remote_release = !remote_press_choice_.empty();
        const auto shutter_open = [&] {
            if (use_remote_release) {
                sdk.set_choice_value(handle, "eosremoterelease", remote_press_choice_);
            } else {
                sdk.set_toggle_value(handle, "bulb", true);
            }
        };
        // Elapsed host open/close command boundaries include event-pump overruns, not file wait or decode.
        // Physical shutter latency is camera-dependent and needs rig measurement.
        c.exposure_started();
        util::TaskClock::clock::time_point held_from;
        const auto send_close = [&] {
            if (use_remote_release) {
                sdk.set_choice_value(handle, "eosremoterelease", remote_release_choice_);
            } else {
                sdk.set_toggle_value(handle, "bulb", false);
            }
        };
        const auto shutter_close = [&] {
            held_s = std::chrono::duration<double>(clock_.now() - held_from).count();
            send_close();
        };

        open_or_close(shutter_open, send_close);
        // The open command's own round trip (about 80 ms on a Canon EOS 70D, #3201) is not counted as exposure.
        held_from = clock_.now();
        hold_with_events(c, handle,
                         std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(duration_s)), true,
                         shutter_close);
        // A StopExposure shortens the exposure, and with it the dark frame of a body that takes one.
        return wait_for_bulb_file(c, handle, std::min(duration_s, held_s));
    }

    // The eosremoterelease sequence for a body with mirror lock-up on (never gp_camera_capture, which times out
    // after 60 s): press and release to raise the mirror, settle, then press and release again to take the frame
    // (`hold` keeps the second press down for the exposure, the bulb case). The frame arrives as a file-added
    // event, so it is waited for like a bulb frame.
    //
    // The settle runs on the TaskClock and pumps events like the hold. An abort cuts it short but does not skip
    // the second pair: the mirror is up, and a body left there would fire on the NEXT exposure's first press.
    // The frame it takes is discarded by run_exposure(). A StopExposure leaves the settle alone, since its frame is
    // kept, and ends only the bulb hold (#4175).
    GPhotoCaptureResult mlu_capture_with_abort(util::CaptureControl& c, int handle, double duration_s, bool hold,
                                               double& held_s) {
        using clock = util::TaskClock::clock;
        auto& sdk = sdk_;
        const auto press = [&] { sdk.set_choice_value(handle, "eosremoterelease", remote_release_pair_->first); };
        const auto release = [&] { sdk.set_choice_value(handle, "eosremoterelease", remote_release_pair_->second); };

        open_or_close(press, release);
        release();  // the mirror is up
        hold_with_events(c, handle, options_.mirror_lockup_settle, false, [] {});
        c.exposure_started();
        open_or_close(press, release);
        const auto held_from = clock_.now();  // the press's round trip is not exposure (#3201)
        if (hold) {
            hold_with_events(c, handle,
                             std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(duration_s)),
                             true, [&] {
                                 held_s = std::chrono::duration<double>(clock_.now() - held_from).count();
                                 release();
                             });
        } else {
            release();
        }
        return wait_for_bulb_file(c, handle, hold ? std::min(duration_s, held_s) : duration_s,
                                  "Mirror lock-up capture");
    }

    // Reads only the SDK: start_exposure calls it under mutex_, the connect with mutex_ released (the handle is not
    // yet published). True when the camera's own mirror lock-up (MLU) menu item is on. Single-widget
    // lookups only (docs/failures/0009): Canon 70D `mirrorlock` (0/1, writable but never written here), else
    // Canon 250D `mirrorlockstatus` (read-only, 0 off, 1 on, 2 after the first press). Any non-zero number is
    // on, so a leftover 2 never reads as off and sends the body to a stalling gp_camera_capture. A body with
    // neither widget is MLU off, which keeps the single-capture path.
    bool mirror_lockup_on(int handle) {
        for (const char* name : {"mirrorlock", "mirrorlockstatus"}) {
            if (!sdk_.has_widget(handle, name)) continue;
            const std::string value = to_lower(sdk_.get_text_value(handle, name));
            char* end = nullptr;
            const double number = std::strtod(value.c_str(), &end);
            if (end != value.c_str()) return number != 0.0;
            return value == "on" || value == "true" || value == "yes";
        }
        return false;
    }

    // Connect only, camera idle, mutex_ released; reads only options_. Writes the Nikon longexpnr widget once when the
    // config asks for "on" or "off"; "camera" writes nothing. Never fails the connect: a body without the widget (every
    // Canon tested) or a refused write logs a WARN and the connect carries on. The choice text is matched
    // without regard to case against the camera's own list, because libgphoto2 translates On/Off.
    void apply_long_exposure_nr(GPhotoSDK& sdk, int handle) {
        const std::string& mode = options_.long_exposure_nr;
        if (mode != "on" && mode != "off") return;
        try {
            if (!sdk.has_widget(handle, "longexpnr")) {
                ALPACA_LOG_WARN(kLogTag, "long-exposure NR is not settable on this camera; set it in the camera menu");
                return;
            }
            const auto choices = sdk.get_choices(handle, "longexpnr");
            const auto match = std::find_if(choices.begin(), choices.end(),
                                            [&](const std::string& choice) { return to_lower(choice) == mode; });
            if (match == choices.end()) {
                ALPACA_LOG_WARN(kLogTag, "long-exposure NR has no \"" + mode +
                                             "\" choice on this camera; set it in the camera menu");
                return;
            }
            sdk.set_choice_value(handle, "longexpnr", *match);
        } catch (const GPhotoDeviceGoneException&) {
            throw;
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN(kLogTag, "long-exposure NR could not be set (" + std::string(e.what()) +
                                         "); set it in the camera menu");
        }
    }

    // Requires mutex_ held. Populates the geometry properties (CameraXSize/
    // YSize, BayerOffsetX/Y, MaxADU) shared by both a real decoded exposure
    // and a cache-hit/priming-capture result that never touches the exposure session.
    void set_geometry_locked(int width, int height, int bayer_offset_x, int bayer_offset_y, int max_adu,
                             SensorType sensor_type = SensorType::RGGB) {
        camera_x_size_ = width;
        camera_y_size_ = height;
        bayer_offset_x_ = bayer_offset_x;
        bayer_offset_y_ = bayer_offset_y;
        max_adu_ = max_adu;
        sensor_type_ = sensor_type;
        geometry_known_ = true;

        // Each side of the subframe the client has not set covers the rest of the sensor.
        start_x_ = start_x_.value_or(0);
        start_y_ = start_y_.value_or(0);
        num_x_ = num_x_.value_or(std::max(1, width - *start_x_));
        num_y_ = num_y_.value_or(std::max(1, height - *start_y_));
    }

    // Requires mutex_ held; applies a freshly decoded frame's geometry and returns it cropped to the
    // client-requested software ROI (StartX/StartY/NumX/NumY), clamped to
    // the frame bounds.
    ImageArray apply_decoded_frame_locked(const DecodedFrame& frame) {
        set_geometry_locked(frame.width, frame.height, frame.bayer_offset_x, frame.bayer_offset_y, frame.max_adu,
                            frame.sensor_type);
        sensor_temperature_ = frame.sensor_temperature;

        const int origin_x = std::clamp(start_x_.value_or(0), 0, frame.width - 1);
        const int origin_y = std::clamp(start_y_.value_or(0), 0, frame.height - 1);
        const int crop_w = std::clamp(num_x_.value_or(frame.width), 1, frame.width - origin_x);
        const int crop_h = std::clamp(num_y_.value_or(frame.height), 1, frame.height - origin_y);

        return ImageArray{crop_pixels(frame, origin_x, origin_y, crop_w, crop_h), crop_w, crop_h, 2};
    }

    // The frame's pixels inside the crop rectangle, row by row.
    static std::vector<std::int32_t> crop_pixels(const DecodedFrame& frame, int origin_x, int origin_y, int crop_w,
                                                 int crop_h) {
        if (crop_w == frame.width && crop_h == frame.height && origin_x == 0 && origin_y == 0) {
            return frame.pixels;
        }
        std::vector<std::int32_t> out(static_cast<std::size_t>(crop_w) * crop_h);
        for (int row = 0; row < crop_h; ++row) {
            const std::int32_t* src_row =
                frame.pixels.data() + static_cast<std::size_t>(row + origin_y) * frame.width + origin_x;
            std::copy(src_row, src_row + crop_w, out.data() + static_cast<std::size_t>(row) * crop_w);
        }
        return out;
    }
};

DecodedFrame LibRawDecoder::decode(const std::vector<std::uint8_t>& raw_bytes) {
    // On the heap: a LibRaw is about 750 KB. Built with Ubuntu 24.04's gcc 13 (stack-clash protection and the stack
    // protector on by default), a throw out of a function holding one on the stack is not unwound and ends the
    // process in std::terminate, so a frame libraw refuses (a camera left on JPEG) killed the server (#2883).
    const auto owner = std::make_unique<LibRaw>();
    LibRaw& processor = *owner;
    int rc = processor.open_buffer(raw_bytes.data(), raw_bytes.size());
    if (rc != LIBRAW_SUCCESS) {
        throw AlpacaException(std::string("libraw failed to open captured frame: ") + libraw_strerror(rc),
                              AlpacaError::DriverException);
    }
    rc = processor.unpack();
    if (rc != LIBRAW_SUCCESS) {
        throw AlpacaException(std::string("libraw failed to unpack captured frame: ") + libraw_strerror(rc),
                              AlpacaError::DriverException);
    }

    const auto& sizes = processor.imgdata.sizes;
    const ushort* raw_image = processor.imgdata.rawdata.raw_image;
    if (raw_image == nullptr || sizes.width == 0 || sizes.height == 0) {
        throw AlpacaException("libraw produced no Bayer data for this frame", AlpacaError::DriverException);
    }

    DecodedFrame frame;
    frame.width = sizes.width;
    frame.height = sizes.height;
    frame.pixels.resize(static_cast<std::size_t>(frame.width) * static_cast<std::size_t>(frame.height));
    for (int row = 0; row < frame.height; ++row) {
        const ushort* src_row =
            raw_image + static_cast<std::size_t>(row + sizes.top_margin) * sizes.raw_width + sizes.left_margin;
        std::int32_t* dst_row = frame.pixels.data() + static_cast<std::size_t>(row) * frame.width;
        for (int col = 0; col < frame.width; ++col) {
            dst_row[col] = static_cast<std::int32_t>(src_row[col]);
        }
    }

    // Bayer phase of the top-left 2x2 tile: find which cell libraw
    // reports as the red channel.
    const char* cdesc = processor.imgdata.idata.cdesc;
    frame.bayer_offset_x = 0;
    frame.bayer_offset_y = 0;
    for (int y = 0; y < 2; ++y) {
        for (int x = 0; x < 2; ++x) {
            int color_index = processor.COLOR(y, x);
            if (color_index >= 0 && color_index < 4 && cdesc[color_index] == 'R') {
                frame.bayer_offset_x = x;
                frame.bayer_offset_y = y;
            }
        }
    }
    frame.sensor_type = SensorType::RGGB;  // Nikon/Canon/Sony DSLR sensors are all standard Bayer RGGB variants

    frame.max_adu = processor.imgdata.color.maximum > 0 ? static_cast<int>(processor.imgdata.color.maximum) : 65535;

    float sensor_temp = processor.imgdata.makernotes.common.SensorTemperature;
    if (sensor_temp > -273.15f) {
        frame.sensor_temperature = static_cast<double>(sensor_temp);
    }

    return frame;
}

std::unique_ptr<CameraDriver> create_gphoto_camera(int device_number, int camera_index, const GPhotoOptions& options) {
    static LibRawDecoder decoder;
    return std::make_unique<GPhotoCameraDriver>(device_number, camera_index, GPhotoSDKWrapper::instance(), decoder,
                                                util::default_task_clock(), options);
}

std::unique_ptr<CameraDriver> create_gphoto_camera(int device_number, int camera_index, GPhotoSDK& sdk,
                                                   RawDecoder& decoder, util::TaskClock& clock,
                                                   const GPhotoOptions& options) {
    return std::make_unique<GPhotoCameraDriver>(device_number, camera_index, sdk, decoder, clock, options);
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(CameraDriver& driver) {
    return dynamic_cast<GPhotoCameraDriver&>(driver).consume_link_lost_at_for_testing();
}

GPhotoCameraSeams& seams_for_testing(CameraDriver& driver) { return dynamic_cast<GPhotoCameraDriver&>(driver).seams(); }

}  // namespace alpacacore::vendor::gphoto
