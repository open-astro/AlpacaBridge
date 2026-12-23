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

#include <alpacacore/observingconditions_driver.h>
#include <alpacacore/util/http_client.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/allsky/allsky_image_analysis.h>

#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace alpacacore::vendor::allsky {

/// The largest frame download: a full allsky JPEG is several MB (4056x3040 frames are 3.5 to 4.2 MB).
inline constexpr std::size_t kAllskyMaxImageBytes = std::size_t{16} * 1024 * 1024;

/// The longest imageUrl a driver takes (decision 0007 rule 5: a URL a client sets has a size cap).
inline constexpr std::size_t kAllskyMaxUrlBytes = 2048;

struct AllskyCameraConfig {
    std::string image_url;  ///< the latest frame, e.g. https://example.org/allsky/image.jpg (http or https)
    double latitude = 0.0;
    double longitude = 0.0;
    int clear_sky_stars = 200;  ///< moved stars a clear moonless night shows: 0 % cloud at or above it
    AllskyRoi roi;
    std::chrono::seconds poll_interval{std::chrono::seconds(60)};  // Allsky writes a frame about every minute
    /// One image request may take this long. A full frame is several MB: a slow link needs a minute for it, so this
    /// is no connection timeout.
    std::chrono::milliseconds timeout{std::chrono::seconds(60)};
};

/// Connect asks HEAD once more after this wait when the first answers 404: a camera's server can answer one 404
/// between two good frames (#3819). A second 404 fails the Connect.
inline constexpr std::chrono::seconds kAllskyProbeRetryDelay{2};

/// The wall clock the sun's altitude is computed from, read at Connect and again at each poll, so a host clock step
/// while connected counts from the next poll (#3970); the time in between comes from the task clock.
using AllskyWallClock = std::function<std::chrono::system_clock::time_point()>;

/// A frame that has not changed for this long is a stalled camera: CloudCover has no value (ValueNotSet). Allsky
/// writes a frame about every minute at night. The bound is never shorter than three poll intervals.
inline constexpr std::chrono::minutes kAllskyStaleAfter{15};

/**
 * @brief Cloud cover from an allsky camera's published JPEG (IObservingConditionsV2: CloudCover only).
 *
 * Each poll is a conditional GET through `http`: when the camera's server answers 304, nothing is downloaded and the
 * held reading keeps its age. A frame is decoded and its stars counted; only stars that moved since a frame at least
 * kAllskyStaticCompareAge older count, and CloudCover is 100 % minus their share of `clear_sky_stars`. CloudCover has
 * no value (ValueNotSet) while the sun is at or above kAllskyNightSunAltitude (CloudCoverDaylight), before the first
 * frame, until a frame kAllskyStaticCompareAge older exists, and once the frame is older than the stale bound.
 *
 * Connect only checks that the image is there (HEAD, asked once more after kAllskyProbeRetryDelay on a 404); the
 * first frame follows on the poll. Disconnect ends a request in flight, the Connect's too, within about a second.
 * Refresh wakes the poll and returns; the held reading is served until the new frame is there.
 *
 * @param http The image requests (decision 0023; a test seam, it must be thread-safe: the connect thread and
 *             the poll call it)
 * @param clock The poll's wait, the reading ages, the 5-minute compare, the link-fault stamp and the time since
 *              the last wall clock read, which the sun check adds to it (decision 0005; the clock must outlive the
 *              driver)
 * @param wall The wall time, read at Connect and at each poll (system_clock::now when empty)
 */
std::unique_ptr<ObservingConditionsDriver> create_allsky_observingconditions(int device_number,
                                                                             const AllskyCameraConfig& config,
                                                                             std::shared_ptr<util::HttpClient> http,
                                                                             util::TaskClock& clock,
                                                                             AllskyWallClock wall = {});

/// The production driver: the libcurl client and the real clocks.
std::unique_ptr<ObservingConditionsDriver> create_allsky_observingconditions(int device_number,
                                                                             const AllskyCameraConfig& config);

/// Test seams of the allsky driver (issue #3888): each field replaces one slot's thread factory.
struct AllskyObservingConditionsSeams {
    /// The poll slot, so a case can make the poll's start at the end of a Connect fail. Set it while no Connect is in
    /// flight.
    util::TestSpawn poll_spawn;
};

/// The seams of a driver from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
AllskyObservingConditionsSeams& seams_for_testing(ObservingConditionsDriver& driver);

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
/// come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(ObservingConditionsDriver& driver);

}  // namespace alpacacore::vendor::allsky
