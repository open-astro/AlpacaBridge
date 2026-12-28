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

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/async_connectable.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/http_client.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/allsky/allsky_observingconditions_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_set>
#include <utility>
#include <vector>

namespace alpacacore::vendor::allsky {

namespace {

constexpr const char* kDriverComponent = "Allsky";

// Decision 0009 rule 1: three failed poll fetches in a row latch the link fault, as every polled driver.
constexpr int kFailuresToLatch = 3;

// The retry wait checks for a Disconnect at least this often (#3819).
constexpr std::chrono::milliseconds kProbeRetrySlice{50};

// How long star positions are kept: a frame is compared with the newest one kAllskyStaticCompareAge older.
constexpr std::chrono::hours kStarHistory{2};

// How many frames' positions are held at most, the oldest dropped first, and how far apart: a frame that a Refresh
// brings sooner after the last held one is measured but not held. Together they always span more than
// kAllskyStaticCompareAge, so dropping a frame never takes away the one to compare with.
constexpr std::size_t kMaxHeldFrames = 32;
constexpr std::chrono::seconds kHeldFrameSpacing{20};
static_assert((kMaxHeldFrames - 2) * kHeldFrameSpacing > kAllskyStaticCompareAge);

// A poll that finds the wall clock this far from the task clock's count since the last read logs a host clock step.
// NTP's slew stays well below it; the sun takes the new time either way.
constexpr std::chrono::seconds kWallStepLogged{60};

using TaskTime = util::TaskClock::clock::time_point;

// Takes its copy by value and edits it in place (#2894).
std::string normalize_property_name(std::string name) {
    name.erase(std::remove_if(name.begin(), name.end(), [](unsigned char ch) { return !std::isalnum(ch); }),
               name.end());
    for (char& ch : name) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return name;
}

// The sensor names IObservingConditions defines, normalized: a name outside the set is InvalidValue, one inside it
// that the camera does not measure is NotImplemented.
bool is_ascom_sensor_name(const std::string& normalized) {
    static const std::unordered_set<std::string> kSensorNames = {
        "cloudcover",     "dewpoint", "humidity",    "pressure",      "rainrate", "skybrightness", "skyquality",
        "skytemperature", "starfwhm", "temperature", "winddirection", "windgust", "windspeed"};
    return kSensorNames.count(normalized) != 0;
}

std::string fixed(double v, const char* format) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), format, v);
    return buf;
}

// One fetch's outcome: a new frame measured, or the server's word that the held one is still the latest (304).
struct Fetched {
    bool not_modified = false;
    std::size_t image_hash = 0;  // the frame's bytes: the same bytes again are no new reading
    std::string etag;
    std::string last_modified;
    AllskyAnalysis analysis;
};

// The star positions of one earlier frame, kept to tell stars (they drift) from what stands still.
struct FrameStars {
    TaskTime at{};
    int width = 0;
    int height = 0;
    std::vector<AllskyPoint> positions;
};

// The last measured frame.
struct Reading {
    std::size_t image_hash = 0;
    int stars = 0;
    int moving = -1;  // stars that moved since a frame kAllskyStaticCompareAge older; -1: no such frame yet
    bool crowded = false;  // over kAllskyMaxStars point sources: no sky was measured, and `moving` stays -1
    double cloud_cover = 0.0;
    TaskTime at{};  // when this frame first arrived, on the task clock: an unchanged frame keeps it
};

class AllskyObservingConditionsDriver final : public ObservingConditionsDriver, protected alpacacore::AsyncConnectable {
public:
    ALPACA_EXPOSE_CONNECT_ERROR()

    AllskyObservingConditionsDriver(int device_number, AllskyCameraConfig config,
                                    std::shared_ptr<util::HttpClient> http, util::TaskClock& clock,
                                    AllskyWallClock wall)
        : AsyncConnectable(kDriverComponent),
          device_number_(device_number),
          config_(std::move(config)),
          http_(std::move(http)),
          clock_(clock),
          wall_(wall ? std::move(wall) : AllskyWallClock([] { return std::chrono::system_clock::now(); })),
          abort_([this] { return disconnects_.load() > 0 || connect_cancel()->load(); }),
          poll_op_("Allsky poll", poll_generation_, clock) {
        seams_.poll_spawn.bind(poll_op_);
        if (config_.image_url.empty()) {
            throw AlpacaException("Allsky imageUrl is required", AlpacaError::InvalidValue);
        }
        // Decision 0007 rule 5: a URL a client sets is http or https and capped, refused here rather than at the
        // first fetch. HttpClient holds every request and redirect to http and https as well (decision 0023).
        if (config_.image_url.size() > kAllskyMaxUrlBytes) {
            throw AlpacaException("Allsky imageUrl is over " + std::to_string(kAllskyMaxUrlBytes) + " bytes",
                                  AlpacaError::InvalidValue);
        }
        if (!has_http_scheme(config_.image_url)) {
            throw AlpacaException("Allsky imageUrl must start with http:// or https://", AlpacaError::InvalidValue);
        }
        if (!http_) {
            throw AlpacaException("Allsky HTTP client is required", AlpacaError::InvalidValue);
        }
    }

    static bool has_http_scheme(const std::string& url) {
        const auto starts = [&](std::string_view prefix) {
            return url.size() > prefix.size() &&
                   std::equal(prefix.begin(), prefix.end(), url.begin(),
                              [](char a, char b) { return a == std::tolower(static_cast<unsigned char>(b)); });
        };
        return starts("http://") || starts("https://");
    }

    ~AllskyObservingConditionsDriver() override {
        // For good: a request in flight ends now, not at its timeout, and a Connect that starts late sends none.
        abort_.abort();
        // Blocks new connection tasks, then joins the one in flight, before any member it touches goes.
        shutdown_connection();
        stop_polling();
    }

    int get_device_number() const override { return device_number_; }
    std::string get_name() const override { return "Allsky Camera"; }
    DeviceType get_device_type() const override { return DeviceType::ObservingConditions; }
    std::string fallback_unique_id() const override { return "ALLSKY_OC_" + std::to_string(device_number_); }
    std::string get_description() const override { return "Cloud cover from the star count of an allsky camera image"; }
    std::string get_driver_info() const override { return "AlpacaCore Allsky ObservingConditions Driver"; }
    std::string get_driver_version() const override { return alpacacore::kVersion; }
    int get_interface_version() const override { return 2; }

    bool get_connected() const override { return connected_.load(); }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    // Decision 0009 rule 5: the one fault text.
    std::string get_link_fault() const override {
        std::lock_guard<std::mutex> lock(data_mutex_);
        return link_health_.fault();
    }

    void set_connected(bool connected) override {
        // Counted before the lock: a Connect holds it for its whole HEAD, and this Disconnect ends that HEAD and the
        // poll's download.
        if (!connected) disconnects_.fetch_add(1);
        // Whole transitions are serialized against each other (#528); getters never take this lock.
        std::lock_guard<std::mutex> transition(transition_mutex_);
        const DisconnectDone done{connected ? nullptr : &disconnects_};
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) {
            std::lock_guard<std::mutex> lock(data_mutex_);
            link_health_.reset();  // rule 5: a recorded Disconnect ends the kept fault text too
            return;
        }
        if (connected && consume_pending_disconnect(connected_.load())) {
            return;
        }
        if (connected) {
            if (connected_.load()) {
                return;  // idempotent: connected, and the poll is running
            }
            // Decision 0009 rule 4: only this Connect relinks a lost feed. Join the poll that lost it.
            stop_polling();
            {
                std::lock_guard<std::mutex> lock(data_mutex_);
                link_health_.reset();
                clear_reading_locked();
                wall_anchor_ = wall_();
                task_anchor_ = clock_.now();
            }
            (void)link_lost_at_.consume();
            probe();
            connected_.store(true);
            try {
                start_polling();
            } catch (...) {
                connected_.store(false);  // no poll thread: do not report Connected
                throw;
            }
        } else {
            stop_polling();  // joins the poll; its download in flight ends on disconnects_
            connected_.store(false);
            std::lock_guard<std::mutex> lock(data_mutex_);
            link_health_.reset();
            clear_reading_locked();
        }
    }

    // Each frame is one reading, so the only valid AveragePeriod is 0.
    double get_average_period() const override { return 0.0; }

    void set_average_period(double period) override {
        if (period != 0.0) {
            throw AlpacaException("AveragePeriod must be 0: each allsky frame is one reading",
                                  AlpacaError::InvalidValue);
        }
    }

    double get_cloud_cover() const override {
        std::lock_guard<std::mutex> lock(data_mutex_);
        require_connected_locked();
        require_not_faulted_locked();
        // First: by day the camera may publish nothing, and that is no missing reading. Night is decided now, not when
        // the frame came: a 304 keeps the frame, and with it the time it came.
        if (sun_altitude_deg(wall_now_locked(), config_.latitude, config_.longitude) >= kAllskyNightSunAltitude) {
            throw CloudCoverDaylight("Cloud cover is only measured at night (sun below -6 degrees)");
        }
        if (!reading_) {
            throw AlpacaException("No allsky frame measured yet", AlpacaError::ValueNotSet);
        }
        if (reading_->crowded) {
            throw AlpacaException("The allsky frame shows " + std::to_string(reading_->stars) +
                                      " point sources, more than a sky has: no cloud cover is measured from it",
                                  AlpacaError::ValueNotSet);
        }
        if (reading_->moving < 0) {
            throw AlpacaException(
                "Cloud cover needs a frame 5 minutes older to compare with: stars move, overlays and "
                "hot pixels do not",
                AlpacaError::ValueNotSet);
        }
        const auto age = clock_.now() - reading_->at;
        if (age >= stale_after()) {
            throw AlpacaException("The allsky camera has published no new frame for " +
                                      std::to_string(std::chrono::duration_cast<std::chrono::seconds>(age).count()) +
                                      " s",
                                  AlpacaError::ValueNotSet);
        }
        return reading_->cloud_cover;
    }

    double get_dew_point() const override { return not_measured("DewPoint"); }
    double get_humidity() const override { return not_measured("Humidity"); }
    double get_pressure() const override { return not_measured("Pressure"); }
    double get_rain_rate() const override { return not_measured("RainRate"); }
    double get_sky_brightness() const override { return not_measured("SkyBrightness"); }
    double get_sky_quality() const override { return not_measured("SkyQuality"); }
    double get_sky_temperature() const override { return not_measured("SkyTemperature"); }
    double get_star_fwhm() const override { return not_measured("StarFWHM"); }
    double get_temperature() const override { return not_measured("Temperature"); }
    double get_wind_direction() const override { return not_measured("WindDirection"); }
    double get_wind_gust() const override { return not_measured("WindGust"); }
    double get_wind_speed() const override { return not_measured("WindSpeed"); }

    double get_time_since_last_update(std::string_view property_name) const override {
        const std::string key = normalize_property_name(std::string(property_name));
        if (!key.empty() && !is_ascom_sensor_name(key)) {
            throw AlpacaException("Unknown sensor property", AlpacaError::InvalidValue);
        }
        std::lock_guard<std::mutex> lock(data_mutex_);
        require_connected_locked();  // parameter validation precedes the connection check (ASCOM contract)
        if (!key.empty() && key != "cloudcover") {
            throw AlpacaException("Sensor not implemented", AlpacaError::PropertyNotImplemented);
        }
        require_not_faulted_locked();
        if (!reading_) {
            return -1.0;
        }
        return std::chrono::duration<double>(clock_.now() - reading_->at).count();
    }

    // Fixed text, so it needs no connection (ASCOM: SensorDescription works while disconnected).
    std::string get_sensor_description(std::string_view property_name) const override {
        const std::string key = normalize_property_name(std::string(property_name));
        if (!is_ascom_sensor_name(key)) {
            throw AlpacaException("Unknown sensor property", AlpacaError::InvalidValue);
        }
        if (key != "cloudcover") {
            throw AlpacaException("Sensor not implemented", AlpacaError::PropertyNotImplemented);
        }
        return "Cloud cover from the allsky image's star count, stars that moved over 5 minutes only (" +
               std::to_string(config_.clear_sky_stars) + " stars = clear); night only";
    }

    // Wakes the poll and returns: a download takes up to config_.timeout. The poll fetches after this call, also when
    // it was downloading during it. Only the poll stores a reading, so an older frame never replaces a newer one. Until
    // the new frame is there, CloudCover and TimeSinceLastUpdate answer from the held one.
    void refresh() override {
        require_connected();
        poll_op_.wake();
    }

    std::optional<TaskTime> consume_link_lost_at_for_testing() { return link_lost_at_.consume(); }

    // The test seams, for seams_for_testing().
    AllskyObservingConditionsSeams& seams() { return seams_; }

private:
    // Takes a Disconnect off the count when it ends, before transition_mutex_ is released to a next Connect.
    struct DisconnectDone {
        std::atomic<int>* count;
        ~DisconnectDone() {
            if (count != nullptr) count->fetch_sub(1);
        }
    };

    // NotConnected before a NotImplemented answer (ASCOM contract precedence).
    void require_connected() const {
        std::lock_guard<std::mutex> lock(data_mutex_);
        require_connected_locked();
    }

    // Checked under data_mutex_: the poll drops connected_ under this lock when it loses the camera.
    void require_connected_locked() const {
        if (!connected_.load()) {
            throw AlpacaException(not_connected_text_locked(), AlpacaError::NotConnected);
        }
    }

    std::string not_connected_text_locked() const {
        if (link_health_.faulted()) {
            return "Allsky camera lost (" + link_health_.fault() + "); Connect again when it answers";
        }
        return "Device not connected";
    }

    // Decision 0009 rule 1: while the fault is latched the last reading is not served.
    void require_not_faulted_locked() const {
        if (link_health_.faulted()) {
            throw AlpacaException("Allsky camera communications compromised: " + link_health_.fault(),
                                  AlpacaError::DriverException);
        }
    }

    double not_measured(const char* name) const {
        require_connected();
        throw AlpacaException(std::string(name) + " not implemented: the allsky camera measures cloud cover only",
                              AlpacaError::PropertyNotImplemented);
    }

    std::chrono::nanoseconds stale_after() const {
        return std::max<std::chrono::nanoseconds>(kAllskyStaleAfter, 3 * config_.poll_interval);
    }

    // The wall time now: the wall clock last read, at Connect or at a poll, plus the task clock's time since
    // (decision 0005).
    std::chrono::system_clock::time_point wall_now_locked() const {
        return wall_anchor_ +
               std::chrono::duration_cast<std::chrono::system_clock::duration>(clock_.now() - task_anchor_);
    }

    // Each poll reads the wall clock again, so a host clock step while connected reaches the sun check within one
    // poll (#3970): a board with no battery-backed clock can boot hours behind and be stepped by NTP after a client
    // connected, and a Conditions Safety monitor holds the connection for as long as the bridge runs. The frame times
    // and the 5-minute compare stay on the task clock.
    void anchor_wall_locked() {
        const auto wall = wall_();
        const auto step = std::chrono::duration_cast<std::chrono::seconds>(wall - wall_now_locked());
        if (step >= kWallStepLogged || step <= -kWallStepLogged) {
            ALPACA_LOG_INFO(kDriverComponent, "Host clock stepped by " + std::to_string(step.count()) +
                                                  " s since the last poll: the sun is computed from the new time");
        }
        wall_anchor_ = wall;
        task_anchor_ = clock_.now();
    }

    // A client's Disconnect and Connect drop the held reading and its HTTP validators, but keep the star positions
    // (#3865): a client that reconnects more often than every 5 minutes would otherwise never hold a frame 5 minutes
    // older to compare with. Each frame keeps its task-clock time, which a Connect does not restart, so the compare
    // still needs one at least 5 real minutes older, and a frame older than kStarHistory is dropped before the
    // compare. A lost camera clears the positions too (note_poll_failure).
    void clear_reading_locked() {
        reading_.reset();
        etag_.clear();
        last_modified_.clear();
    }

    // Connect: the image is there. HEAD fetches no body, so a wrong URL fails the Connect and no client waits for a
    // whole frame. A server that does not answer HEAD (405, 501) still serves the image. A camera's server can answer
    // one 404 between two good frames, as a poll tolerates it, so a 404 is asked again once after
    // kAllskyProbeRetryDelay; a second 404 is a wrong URL (#3819).
    void probe() {
        long status = head_status();
        if (status == 404) {
            ALPACA_LOG_INFO(kDriverComponent, "Allsky image URL answered HTTP 404 at Connect: asking once more in " +
                                                  std::to_string(kAllskyProbeRetryDelay.count()) + " s");
            wait_before_probe_retry();
            status = head_status();
        }
        if (status >= 400 && status != 405 && status != 501) {
            throw AlpacaException("Allsky image URL answered HTTP " + std::to_string(status),
                                  AlpacaError::DriverException);
        }
    }

    long head_status() {
        util::HttpGetOptions options;
        options.accept = "image/jpeg";
        options.max_body_bytes = kAllskyMaxImageBytes;
        options.abort = &abort_;
        try {
            return http_->head(config_.image_url, config_.timeout, options).status;
        } catch (const util::HttpAborted&) {
            throw_connect_cancelled();
        }
    }

    [[noreturn]] static void throw_connect_cancelled() {
        throw AlpacaException("Allsky camera connection cancelled by Disconnect", AlpacaError::NotConnected);
    }

    // The wait before the second HEAD, on the task clock (decision 0005). What aborts a request (a Disconnect, the
    // destructor) ends it within kProbeRetrySlice too, and the Connect fails NotConnected.
    void wait_before_probe_retry() {
        const auto ended = [&] { return abort_.aborted(); };
        const auto deadline = clock_.now() + kAllskyProbeRetryDelay;
        std::unique_lock<std::mutex> lock(probe_retry_mutex_);
        for (;;) {
            if (ended()) throw_connect_cancelled();
            const auto left = deadline - clock_.now();
            if (left <= std::chrono::nanoseconds::zero()) {
                return;
            }
            (void)clock_.wait_for(lock, probe_retry_cv_, std::min<std::chrono::nanoseconds>(left, kProbeRetrySlice),
                                  ended);
        }
    }

    // One conditional GET for the latest frame, sent with the held frame's validators, and the frame measured. Throws
    // when the request fails, answers 400 and up, or the body is no whole JPEG.
    Fetched fetch_frame() const {
        util::HttpGetOptions options;
        options.accept = "image/jpeg";
        options.max_body_bytes = kAllskyMaxImageBytes;
        options.abort = &abort_;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            if (reading_) {
                options.if_none_match = etag_;
                options.if_modified_since = last_modified_;
            }
        }
        const util::HttpResponse response = http_->get_with(config_.image_url, config_.timeout, options);
        if (response.status == 304) {
            if (options.if_none_match.empty() && options.if_modified_since.empty()) {
                throw AlpacaException("Allsky image request answered 304 to an unconditional request",
                                      AlpacaError::DriverException);
            }
            Fetched fetched;
            fetched.not_modified = true;
            return fetched;
        }
        if (response.status >= 400) {
            throw AlpacaException("Allsky image request answered HTTP " + std::to_string(response.status),
                                  AlpacaError::DriverException);
        }
        Fetched fetched;
        fetched.image_hash = std::hash<std::string>{}(response.body);
        fetched.etag = response.etag;
        fetched.last_modified = response.last_modified;
        // Decoded and counted outside data_mutex_: a full frame takes a second on an arm64 board.
        fetched.analysis = analyse_allsky_image(decode_allsky_jpeg(response.body), config_.roi);
        return fetched;
    }

    // A fetched frame into the reading. A 304 changes nothing: the held frame keeps its age.
    void store_locked(const Fetched& fetched) {
        anchor_wall_locked();
        if (fetched.not_modified) {
            ALPACA_LOG_DEBUG(kDriverComponent, "Image unchanged (304): nothing downloaded");
            return;
        }
        etag_ = fetched.etag;
        last_modified_ = fetched.last_modified;
        // A camera that stops publishing keeps serving its last frame: the same bytes again are no new reading, so
        // the reading ages instead of looking fresh.
        if (reading_ && reading_->image_hash == fetched.image_hash) {
            return;
        }
        Reading reading;
        reading.image_hash = fetched.image_hash;
        reading.stars = fetched.analysis.stars;
        reading.at = clock_.now();
        reading.crowded = fetched.analysis.crowded();
        if (reading.crowded) {
            // Held as no reference either: compared with its missing positions, every later detection would count as
            // moved and read the sky clearer than it is.
            ALPACA_LOG_DEBUG(kDriverComponent, "Image: " + std::to_string(reading.stars) +
                                                   " point sources, more than a sky has: not measured");
            reading_ = reading;
            return;
        }
        // Only what moved since a frame at least kAllskyStaticCompareAge older counts: overlay text, a logo, a frame
        // edge or a hot pixel inside the sky circle would count as stars and read the sky clearer than it is.
        // Frames older than kStarHistory go before the compare: they can stand from before a long Disconnect (#3865),
        // and after a sidereal day the stars stand where they stood, so nothing would count as moved.
        while (!history_.empty() && history_.front().at < reading.at - kStarHistory) {
            history_.pop_front();
        }
        const FrameStars* reference = nullptr;
        for (auto it = history_.rbegin(); it != history_.rend(); ++it) {
            if (it->at <= reading.at - kAllskyStaticCompareAge && it->width == fetched.analysis.width &&
                it->height == fetched.analysis.height) {
                reference = &*it;
                break;
            }
        }
        if (reference != nullptr) {
            reading.moving = allsky_moving_stars(fetched.analysis.positions, reference->positions);
            reading.cloud_cover = allsky_cloud_cover(reading.moving, config_.clear_sky_stars);
        }
        const bool night =
            sun_altitude_deg(wall_now_locked(), config_.latitude, config_.longitude) < kAllskyNightSunAltitude;
        ALPACA_LOG_DEBUG(
            kDriverComponent,
            "Image: " + std::to_string(reading.stars) + " stars, " +
                (reading.moving >= 0
                     ? std::to_string(reading.moving) + " moved, cloud " + fixed(reading.cloud_cover, "%.0f") + " %"
                     : std::string("no frame 5 min older to compare yet")) +
                ", sky median " + fixed(fetched.analysis.sky_median, "%.1f") + (night ? ", night" : ", day"));
        if (history_.empty() || reading.at - history_.back().at >= kHeldFrameSpacing) {
            history_.push_back(
                FrameStars{reading.at, fetched.analysis.width, fetched.analysis.height, fetched.analysis.positions});
            if (history_.size() > kMaxHeldFrames) {
                history_.pop_front();
            }
        }
        reading_ = reading;
    }

    // Decision 0006 rule 1: the poll is a slot body. set_connected() runs under transition_mutex_, so a start never
    // races a stop. The first frame is fetched at once: Connect only probed the URL.
    void start_polling() {
        poll_op_.start([this](util::OperationContext& ctx) { poll_loop(ctx); });
    }

    void stop_polling() { poll_op_.cancel_all_and_join(); }

    // One fetch per poll_interval, and one per Refresh in between, which does not move the next scheduled one.
    void poll_loop(util::OperationContext& ctx) {
        TaskTime due = clock_.now();
        do {
            const bool scheduled = clock_.now() >= due;
            std::optional<Fetched> fetched;
            std::string failure;
            bool aborted = false;
            try {
                fetched = fetch_frame();
            } catch (const util::HttpAborted&) {
                aborted = true;
            } catch (const std::exception& e) {
                failure = e.what();
            } catch (...) {
                failure = "Allsky image request failed";
            }
            if (ctx.stop_reason() != util::StopReason::None) {
                return;  // a Disconnect stopped this poll during the fetch: it changes nothing
            }
            if (fetched) {
                note_poll_reply(*fetched);
            } else if (aborted) {
                // A Disconnect ended the download and is about to stop this poll: no failure of the camera.
                ALPACA_LOG_DEBUG(kDriverComponent, "Image request ended by a Disconnect");
            } else if (!scheduled) {
                // Decision 0009 rule 1: only a scheduled poll counts towards the latch.
                ALPACA_LOG_INFO(kDriverComponent, "Refresh failed: " + failure);
            } else if (note_poll_failure(failure)) {
                return;  // decision 0009 rule 4: a lost camera's poll ends; only the client's Connect starts another
            }
            if (scheduled) due = clock_.now() + config_.poll_interval;
        } while (ctx.wait_for_wake(due - clock_.now()));
    }

    void note_poll_reply(const Fetched& fetched) {
        bool restored = false;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            store_locked(fetched);
            restored = link_health_.on_reply();
        }
        if (restored) {
            ALPACA_LOG_INFO(kDriverComponent, "Allsky camera restored: it answered again");
        }
    }

    // Decision 0009 point 2(b), as WeeWX: two poll intervals, never shorter than the default bound.
    std::chrono::nanoseconds loss_bound() const {
        return std::max<std::chrono::nanoseconds>(util::kLinkStalenessBound, 2 * config_.poll_interval);
    }

    // Decision 0009 rules 1 to 3, the WeeWX policy: every failed poll fetch (no reply, a status of 400 or more, a
    // body that is no whole JPEG) counts as one failed exchange; the third in a row latches the fault, stamped on the
    // task clock, and a fault standing past loss_bound() loses the camera. Returns true when this failure lost it.
    bool note_poll_failure(const std::string& reason) {
        const auto now = clock_.now();
        std::optional<std::string> latched;
        int failures = 0;
        bool lost = false;
        std::string fault;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            latched = link_health_.note_failure(reason, kFailuresToLatch, now);
            failures = link_health_.consecutive_failures();
            if (link_health_.fault_stale(now, loss_bound())) {
                connected_.store(false);  // rule 3: every member throws NotConnected; the next Connect starts clean
                clear_reading_locked();
                history_.clear();
                lost = true;
            }
            fault = link_health_.fault();
        }
        if (lost) {
            link_lost_at_.note(now);  // rule 3: stamped once, by the poll that lost the camera
            const auto bound_s = std::chrono::duration_cast<std::chrono::seconds>(loss_bound()).count();
            ALPACA_LOG_ERROR(kDriverComponent, "Allsky camera lost: no good fetch for " + std::to_string(bound_s) +
                                                   " s after the fault latched (" + fault +
                                                   "); Connected is false until the client connects again");
        } else if (latched) {
            ALPACA_LOG_ERROR(kDriverComponent, "Allsky camera faulted: " + *latched);
        } else {
            ALPACA_LOG_WARN(kDriverComponent,
                            "Image poll failed (" + std::to_string(failures) + " in a row): " + reason);
        }
        return lost;
    }

    int device_number_;
    AllskyObservingConditionsSeams seams_;  // test seams, bound in the constructor; empty in production
    AllskyCameraConfig config_;
    std::shared_ptr<util::HttpClient> http_;
    // The poll's wait, the reading ages, the 5-minute compare and the fault stamp (decision 0005).
    util::TaskClock& clock_;
    AllskyWallClock wall_;
    std::atomic<bool> connected_{false};
    // The Disconnects waiting for transition_mutex_ or running under it.
    std::atomic<int> disconnects_{0};
    // Ends the request in flight (the Connect's or the poll's) within about a second: while a Disconnect waits or runs,
    // while one is recorded against an async Connect (connect_cancel()), and for good from the destructor. Never reset,
    // so no late Connect erases the destructor's abort.
    util::HttpAbort abort_;

    // A leaf: guards the reading, the star history, the validators, the wall anchor and link_health_; never held
    // across a fetch or a decode.
    mutable std::mutex data_mutex_;
    util::PolledLinkHealth link_health_;
    util::LinkLostStamp link_lost_at_;
    std::optional<Reading> reading_;
    std::deque<FrameStars> history_;
    std::string etag_;  // the held frame's validators, sent with the next request
    std::string last_modified_;
    std::chrono::system_clock::time_point wall_anchor_{};
    TaskTime task_anchor_{};

    // The Connect's wait before its second HEAD (#3819); nothing notifies it, it wakes every kProbeRetrySlice.
    std::mutex probe_retry_mutex_;
    std::condition_variable probe_retry_cv_;

    // Guards set_connected() against a concurrent set_connected() only (#528).
    std::mutex transition_mutex_;
    // Last, so the slot is destroyed (and its body joined) before anything the body touches.
    util::OperationGeneration poll_generation_;
    util::AsyncOperation poll_op_;
};

}  // namespace

std::unique_ptr<ObservingConditionsDriver> create_allsky_observingconditions(int device_number,
                                                                             const AllskyCameraConfig& config,
                                                                             std::shared_ptr<util::HttpClient> http,
                                                                             util::TaskClock& clock,
                                                                             AllskyWallClock wall) {
    return std::make_unique<AllskyObservingConditionsDriver>(device_number, config, std::move(http), clock,
                                                             std::move(wall));
}

std::unique_ptr<ObservingConditionsDriver> create_allsky_observingconditions(int device_number,
                                                                             const AllskyCameraConfig& config) {
    return create_allsky_observingconditions(
        device_number, config, util::make_curl_http_client("AlpacaBridge-Allsky/1.0"), util::default_task_clock());
}

AllskyObservingConditionsSeams& seams_for_testing(ObservingConditionsDriver& driver) {
    return dynamic_cast<AllskyObservingConditionsDriver&>(driver).seams();
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(ObservingConditionsDriver& driver) {
    return dynamic_cast<AllskyObservingConditionsDriver&>(driver).consume_link_lost_at_for_testing();
}

}  // namespace alpacacore::vendor::allsky
