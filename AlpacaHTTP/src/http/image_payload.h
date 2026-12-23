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

#pragma once

#include <alpacacore/camera_driver.h>

#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <string_view>

#include "device_call.h"

namespace alpacahttp {

struct ImagePayload {
    std::string content_type;
    // The response bytes are `body` then `*tail` from `tail_offset` on
    // (Response::set_body(head, tail, offset)). build() returns a whole body;
    // build_shared() returns a head and the one encoded frame as the tail.
    std::string body;
    std::shared_ptr<const std::string> tail;
    std::size_t tail_offset = 0;
};

// True when the Accept header value asks for application/imagebytes (any case).
bool accepts_imagebytes(std::string_view accept_header);

// The camera imagearray response: ImageBytes when the Accept header asks for it,
// else the JSON ImageArray envelope. Transaction ids come from `call`. Throws an
// AlpacaException with error code DriverException for an image whose shape, data
// length or encoded size is invalid.
ImagePayload build(const alpacacore::ImageArray& image, std::string_view accept_header, const DeviceCall& call);

// How much encoded image data responses may still hold when another image is built: a
// quarter of the memory of the host, within these two bounds. The total is therefore at
// most this limit plus one image, whatever the clients do.
constexpr std::size_t kMinUnsentImageBytes = std::size_t{256} * 1024 * 1024;
constexpr std::size_t kMaxUnsentImageBytes = std::size_t{1024} * 1024 * 1024;
// How long an imagearray GET waits for that before it is refused.
constexpr auto kUnsentImageWait = std::chrono::milliseconds(std::chrono::seconds(30));

// Marks every frame a camera may deliver from here on as a new one. Constructed
// around each non-GET request on a camera device (StartExposure, AbortExposure,
// StopExposure, Connected, Connect, Disconnect, ...): both the constructor and the
// destructor bump, so a request that arrives while the PUT runs or right after it
// never gets a build that began before it.
class ImageBuildEpoch {
public:
    explicit ImageBuildEpoch(const alpacacore::AlpacaDriver* device);
    ~ImageBuildEpoch();
    ImageBuildEpoch(const ImageBuildEpoch&) = delete;
    ImageBuildEpoch& operator=(const ImageBuildEpoch&) = delete;

private:
    const alpacacore::AlpacaDriver* device_;
};

// build(fetch(), ...) with limits on parallel imagearray GETs (#1716):
//  - At most one image build runs at a time, process wide. Requests beyond that wait.
//  - GETs for the same device, encoding and ImageBuildEpoch that arrive while a build
//    is running share it: fetch() runs once, and each of them gets a small head
//    carrying its own ClientTransactionID and ServerTransactionID plus a shared tail,
//    the one encoded frame, never a copy of it.
//  - A GET that arrives after the build gets the same encoded frame too, as long as a
//    response still holds it and `frame_id` is the one the build was given. An empty
//    frame_id means the camera cannot name its frame, so it is fetched again. Nothing is
//    kept once the last response is sent.
//  - No image is built while the encoded frames that responses still hold reach
//    a quarter of the host's memory (kMinUnsentImageBytes, kMaxUnsentImageBytes). The GET
//    waits, and after kUnsentImageWait throws an AlpacaException with DriverException.
// A fetch() or build failure reaches every request that joined the build.
ImagePayload build_shared(const alpacacore::AlpacaDriver* device, const std::string& frame_id,
                          const std::function<alpacacore::ImageArray()>& fetch, std::string_view accept_header,
                          const DeviceCall& call);

#ifdef ALPACAHTTP_ENABLE_TEST_HOOKS
// Test-only: replaces the unsent-image limit and the wait; a limit of 0 restores both.
void set_unsent_image_limits_for_test(std::size_t limit, std::chrono::milliseconds wait);
#endif

}  // namespace alpacahttp
