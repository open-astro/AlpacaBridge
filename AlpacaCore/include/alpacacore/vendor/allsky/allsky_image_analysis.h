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

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

namespace alpacacore::vendor::allsky {

/// An 8-bit grayscale image, row-major.
struct GrayImage {
    int width = 0;
    int height = 0;
    std::vector<std::uint8_t> pixels;
};

/// The region the stars are counted in: a circle, as fractions of the image
/// (centre x of the width, centre y and radius of the height). The defaults fit
/// a fisheye whose sky circle fills the frame height: they leave out the horizon
/// trees, the overlay text in the corners and the edge of the dome.
struct AllskyRoi {
    double center_x = 0.47;
    double center_y = 0.50;
    double radius = 0.36;
};

/// A star's pixel, in the analysed (2x reduced) image.
struct AllskyPoint {
    int x = 0;
    int y = 0;
};

/// The most star positions kept for one frame. A clear night gives a few hundred, a very sensitive camera a few
/// thousand; a line pattern gives hundreds of thousands.
inline constexpr int kAllskyMaxStars = 20'000;

struct AllskyAnalysis {
    int stars = 0;                       ///< point sources found in the circle
    std::vector<AllskyPoint> positions;  ///< where they are (stars of them), or none of them when crowded()
    int width = 0;                       ///< the analysed image's size, which the positions belong to
    int height = 0;
    double sky_median = 0.0;  ///< median sky level in the circle, 0..255 (after the 2x reduction)
    double noise = 0.0;       ///< robust noise of the background-subtracted circle
    double saturated = 0.0;   ///< fraction of the circle that is saturated (moon glare, daylight)

    /// More point sources than a sky shows (over kAllskyMaxStars): a pattern or noise, which measures no sky.
    bool crowded() const { return stars > kAllskyMaxStars; }
};

/// The largest frame decoded, in pixels (width x height), checked from the JPEG header before decoding: the analysis
/// holds about ten bytes a pixel, so a 25 MP frame needs some 250 MB. Allsky cameras give 2 to 12 MP.
inline constexpr long long kAllskyMaxPixels = 25'000'000;

/// The most scans a frame may have, counted before decoding: the decoder walks the whole picture once per scan, even
/// for a scan of a few bytes, so a small file with many scans would hold a core for minutes. A progressive JPEG as
/// encoders write it has about 10.
inline constexpr long long kAllskyMaxScans = 64;

/// The most pixels the decoder may walk over all scans (width x height x scans): 16 scans of the largest frame.
inline constexpr long long kAllskyMaxScannedPixels = 16 * kAllskyMaxPixels;

/// Decode a JPEG to grayscale and halve it (each pixel the mean of a 2x2 block: a 2028x1520 frame becomes
/// 1014x760). Throws AlpacaException (DriverException) for data that is not a whole JPEG (no end marker: caught
/// mid-write) and for a frame over kAllskyMaxPixels, kAllskyMaxScans or kAllskyMaxScannedPixels, which is refused
/// before it is decoded.
GrayImage decode_allsky_jpeg(const std::string& jpeg_bytes);

/// Count stars: smooth (Gaussian, sigma 1 px) to drop single-pixel noise and hot pixels,
/// subtract a star-free background (grey opening 7 px, then a 15 px box), and count the
/// local maxima (7x7) that stand 8 robust sigma above it, inside the circle and away
/// from saturated areas (the moon and its glare).
AllskyAnalysis analyse_allsky_image(const GrayImage& image, const AllskyRoi& roi = {});

/// The stars of @p now that are not within @p tolerance px (each axis) of a star of @p earlier: the ones that moved
/// with the sky. A point that stays put between frames minutes apart is no star but overlay text, a logo, a frame
/// edge or a hot pixel; a star drifts with the sky's rotation (15 degrees an hour), except close to the pole.
int allsky_moving_stars(const std::vector<AllskyPoint>& now, const std::vector<AllskyPoint>& earlier,
                        int tolerance = 1);

/// How much older the frame a new one is compared with must be. Five minutes move a star 1.25 degrees at the
/// celestial equator: several pixels on any allsky frame, so only what stands still stays on the same pixel.
inline constexpr std::chrono::minutes kAllskyStaticCompareAge{5};

/// Cloud cover (%) from a star count, relative to the count a clear moonless night gives.
double allsky_cloud_cover(int stars, int clear_sky_stars);

/// The sun's altitude (degrees) at @p when for an observer at @p latitude/@p longitude
/// (degrees, east positive). NOAA low-precision formulas, about 0.1 degrees.
double sun_altitude_deg(std::chrono::system_clock::time_point when, double latitude, double longitude);

/// The sun altitude below which the sky is dark enough to count stars.
inline constexpr double kAllskyNightSunAltitude = -6.0;

}  // namespace alpacacore::vendor::allsky
