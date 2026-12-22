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

#include "image_payload.h"

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/image_validation.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace alpacahttp {

namespace {
void append_int(std::string& out, std::int64_t value) { out.append(std::to_string(value)); }

// image.data is stored Y-major/X-minor (row-major, one scanline at a time --
// see the decode paths that fill it), but ASCOM's ImageArray wire format
// (both the imagebytes binary payload and the JSON [x][y] nesting below) is
// X-major/Y-minor. Reading it out with x as the outer loop variable directly
// against that row-major layout strides by a full row (width * 4 bytes --
// tens of KB for a real sensor) on every single element: a cache miss on
// nearly every pixel, and a page fault on many, across a multi-hundred-MB
// buffer.
//
// Both JSON and ImageBytes use the same blocked X-major traversal. Blocking
// changes only when a value is read relative to when it is written, never
// which output offset it ends up at.
//
// Measured 5.2x faster overall (5.4s -> 1.0s for a 6016x4016 Int32 frame) on
// an RK3568-class ARM SBC with AlpacaCore's libgphoto2 driver. Larger sensors
// and other cameras still need their own timing validation.
template <typename Visitor>
void for_each_xy_blocked(std::size_t width, std::size_t height, Visitor&& visit) {
    constexpr std::size_t kBlock = 64;
    for (std::size_t by = 0; by < height; by += kBlock) {
        const auto by_end = std::min(by + kBlock, height);
        for (std::size_t bx = 0; bx < width; bx += kBlock) {
            const auto bx_end = std::min(bx + kBlock, width);
            for (std::size_t y = by; y < by_end; ++y) {
                for (std::size_t x = bx; x < bx_end; ++x) {
                    visit(x, y);
                }
            }
        }
    }
}

using ImageShape = alpacacore::util::ImageShape;
using alpacacore::util::throw_invalid_camera_image;
using alpacacore::util::validate_image_data_length;
using alpacacore::util::validate_image_shape;

std::vector<std::int32_t> transpose_xy(const std::vector<std::int32_t>& data, std::size_t width, std::size_t height,
                                       std::size_t channels) {
    std::vector<std::int32_t> out(data.size());
    for_each_xy_blocked(width, height, [&](std::size_t x, std::size_t y) {
        const std::size_t src_base = (y * width + x) * channels;
        const std::size_t dst_base = (x * height + y) * channels;
        for (std::size_t c = 0; c < channels; ++c) {
            out[dst_base + c] = data[src_base + c];
        }
    });
    return out;
}

// Writes the JSON ImageArray into `body`, which the caller owns (an empty string).
void build_image_array_payload(const alpacacore::ImageArray& image, int type, const DeviceCall& call,
                               std::string& body) {
    const ImageShape shape = validate_image_shape(image);
    constexpr std::size_t kBaseJsonSize = 256;
    constexpr auto kMaxSize = std::numeric_limits<std::size_t>::max();
    // One bracket pair per column, one for the outer array and, at rank 3, one per pixel:
    // validate_image_shape() bounds width and height by INT_MAX, so the count stays under
    // (INT_MAX + 1)^2 and twice that fits a size_t.
    constexpr auto kMaxSide = static_cast<std::size_t>(std::numeric_limits<int>::max()) + 1;
    static_assert(kMaxSide * kMaxSide <= (kMaxSize - kBaseJsonSize) / 2, "JSON bracket count must not overflow");
    const std::size_t pixels = shape.element_count / shape.channels;
    const std::size_t bracket_groups = shape.width + 1 + (image.rank == 3 ? pixels : 0);
    const std::size_t fixed_json_size = kBaseJsonSize + bracket_groups * 2;
    // Bounded with the widest value ("-2147483648" and its delimiter) before the data
    // length is checked, as the ImageBytes builder does, so the bound needs no data.
    constexpr std::size_t kMaxBytesPerValue = 12;
    if (shape.element_count > (kMaxSize - fixed_json_size) / kMaxBytesPerValue) {
        throw_invalid_camera_image("JSON payload size overflows addressable memory");
    }
    validate_image_data_length(image, shape);
    const auto [min_value, max_value] = std::minmax_element(image.data.begin(), image.data.end());
    const std::size_t max_value_chars = std::max(std::to_string(*min_value).size(), std::to_string(*max_value).size());
    const std::size_t bytes_per_value = max_value_chars + 1;  // one delimiter per value

    body.reserve(fixed_json_size + shape.element_count * bytes_per_value);
    body.append(call.success_head());
    body.append(",\"Type\":");
    append_int(body, type);
    body.append(",\"Rank\":");
    append_int(body, image.rank);
    body.append(",\"Value\":");

    if (image.rank == 2) {
        const auto width = static_cast<std::uint32_t>(shape.width);
        const auto height = static_cast<std::uint32_t>(shape.height);
        std::vector<std::int32_t> transposed = transpose_xy(image.data, shape.width, shape.height, shape.channels);
        body.push_back('[');
        for (std::uint32_t x = 0; x < width; ++x) {
            if (x > 0) {
                body.push_back(',');
            }
            body.push_back('[');
            for (std::uint32_t y = 0; y < height; ++y) {
                if (y > 0) {
                    body.push_back(',');
                }
                append_int(body, transposed[static_cast<std::size_t>(x) * height + y]);
            }
            body.push_back(']');
        }
        body.push_back(']');
    } else {
        const auto width = static_cast<std::uint32_t>(shape.width);
        const auto height = static_cast<std::uint32_t>(shape.height);
        std::vector<std::int32_t> transposed = transpose_xy(image.data, shape.width, shape.height, shape.channels);
        body.push_back('[');
        for (std::uint32_t x = 0; x < width; ++x) {
            if (x > 0) {
                body.push_back(',');
            }
            body.push_back('[');
            for (std::uint32_t y = 0; y < height; ++y) {
                if (y > 0) {
                    body.push_back(',');
                }
                body.push_back('[');
                std::size_t base = (static_cast<std::size_t>(x) * height + y) * 3;
                for (int c = 0; c < 3; ++c) {
                    if (c > 0) {
                        body.push_back(',');
                    }
                    append_int(body, transposed[base + static_cast<std::size_t>(c)]);
                }
                body.push_back(']');
            }
            body.push_back(']');
        }
        body.push_back(']');
    }

    body.push_back('}');
}

constexpr std::uint32_t kImageTypeInt16 = 1;
constexpr std::uint32_t kImageTypeInt32 = 2;
constexpr std::uint32_t kImageTypeByte = 6;
constexpr std::uint32_t kImageTypeUInt16 = 8;

constexpr std::uint32_t kImageBytesMetadataVersion = 1;
constexpr std::size_t kImageBytesMetadataSize = 11 * sizeof(std::uint32_t);

// The camera's ImageArray is Int32 (the image element type); the transmission type is
// the narrowest that holds the data, and bytes_per_element is always set with it.
struct ImageBytesFormat {
    std::uint32_t image_element_type = kImageTypeInt32;
    std::uint32_t transmission_element_type = kImageTypeUInt16;
    std::size_t bytes_per_element = sizeof(std::uint16_t);
};

ImageBytesFormat choose_image_bytes_format(const alpacacore::ImageArray& image) {
    ImageBytesFormat format;

    if (image.data.empty()) {
        format.transmission_element_type = kImageTypeUInt16;
        format.bytes_per_element = sizeof(std::uint16_t);
        return format;
    }

    auto minmax = std::minmax_element(image.data.begin(), image.data.end());
    std::int64_t min_val = static_cast<std::int64_t>(*minmax.first);
    std::int64_t max_val = static_cast<std::int64_t>(*minmax.second);

    if (min_val >= 0 && max_val <= std::numeric_limits<std::uint8_t>::max()) {
        format.transmission_element_type = kImageTypeByte;
        format.bytes_per_element = sizeof(std::uint8_t);
    } else if (min_val >= 0 && max_val <= std::numeric_limits<std::uint16_t>::max()) {
        format.transmission_element_type = kImageTypeUInt16;
        format.bytes_per_element = sizeof(std::uint16_t);
    } else if (min_val >= std::numeric_limits<std::int16_t>::min() &&
               max_val <= std::numeric_limits<std::int16_t>::max()) {
        format.transmission_element_type = kImageTypeInt16;
        format.bytes_per_element = sizeof(std::int16_t);
    } else {
        format.transmission_element_type = kImageTypeInt32;
        format.bytes_per_element = sizeof(std::int32_t);
    }

    return format;
}

void append_uint32_le(std::string& out, std::uint32_t value) {
    char bytes[4];
    bytes[0] = static_cast<char>(value & 0xFF);
    bytes[1] = static_cast<char>((value >> 8) & 0xFF);
    bytes[2] = static_cast<char>((value >> 16) & 0xFF);
    bytes[3] = static_cast<char>((value >> 24) & 0xFF);
    out.append(bytes, sizeof(bytes));
}

// Writes the ImageBytes payload into `body`, which the caller owns (an empty string).
void build_image_bytes_payload(const alpacacore::ImageArray& image, const ImageBytesFormat& format,
                               const DeviceCall& call, std::string& body) {
    const ImageShape shape = validate_image_shape(image);
    constexpr auto kMaxSize = std::numeric_limits<std::size_t>::max();
    const std::size_t bytes_per_element = format.bytes_per_element;
    if (shape.element_count > (kMaxSize - kImageBytesMetadataSize) / bytes_per_element) {
        throw_invalid_camera_image("payload size overflows addressable memory");
    }
    validate_image_data_length(image, shape);
    const std::size_t data_bytes = shape.element_count * bytes_per_element;
    const std::size_t payload_size = kImageBytesMetadataSize + data_bytes;

    body.reserve(payload_size);

    append_uint32_le(body, kImageBytesMetadataVersion);
    append_uint32_le(body, 0);
    append_uint32_le(body, call.client_tx_id());
    append_uint32_le(body, call.server_tx_id());
    append_uint32_le(body, static_cast<std::uint32_t>(kImageBytesMetadataSize));
    append_uint32_le(body, format.image_element_type);
    append_uint32_le(body, format.transmission_element_type);
    // validate_image_shape() above restricts rank to 2 or 3 before this narrowing.
    append_uint32_le(body, static_cast<std::uint32_t>(image.rank));
    append_uint32_le(body, static_cast<std::uint32_t>(shape.width));
    append_uint32_le(body, static_cast<std::uint32_t>(shape.height));
    append_uint32_le(body, image.rank == 3 ? 3 : 0);
    body.resize(payload_size);

    const auto pack_pixels = [&](auto write_element) {
        auto* output = body.data() + kImageBytesMetadataSize;
        for_each_xy_blocked(shape.width, shape.height, [&](std::size_t x, std::size_t y) {
            const std::size_t src = (y * shape.width + x) * shape.channels;
            const std::size_t dst = (x * shape.height + y) * shape.channels;
            for (std::size_t channel = 0; channel < shape.channels; ++channel) {
                write_element(output + (dst + channel) * format.bytes_per_element, image.data[src + channel]);
            }
        });
    };

    switch (format.transmission_element_type) {
        case kImageTypeByte:
            pack_pixels([](char* output, std::int32_t value) {
                output[0] = static_cast<char>(static_cast<std::uint8_t>(
                    std::clamp<std::int32_t>(value, 0, std::numeric_limits<std::uint8_t>::max())));
            });
            break;
        case kImageTypeUInt16:
            pack_pixels([](char* output, std::int32_t value) {
                const auto packed = static_cast<std::uint16_t>(
                    std::clamp<std::int32_t>(value, 0, std::numeric_limits<std::uint16_t>::max()));
                output[0] = static_cast<char>(packed & 0xFF);
                output[1] = static_cast<char>((packed >> 8) & 0xFF);
            });
            break;
        case kImageTypeInt16:
            pack_pixels([](char* output, std::int32_t value) {
                const auto packed = static_cast<std::uint16_t>(std::clamp<std::int32_t>(
                    value, std::numeric_limits<std::int16_t>::min(), std::numeric_limits<std::int16_t>::max()));
                output[0] = static_cast<char>(packed & 0xFF);
                output[1] = static_cast<char>((packed >> 8) & 0xFF);
            });
            break;
        default:  // kImageTypeInt32, the one other type choose_image_bytes_format() picks
            pack_pixels([](char* output, std::int32_t value) {
                const auto packed = static_cast<std::uint32_t>(value);
                for (unsigned shift = 0; shift < 32; shift += 8) {
                    output[shift / 8] = static_cast<char>((packed >> shift) & 0xFF);
                }
            });
            break;
    }
}

}  // namespace

bool accepts_imagebytes(std::string_view accept_header) {
    return to_lower_copy(std::string(accept_header)).find("application/imagebytes") != std::string::npos;
}

ImagePayload build(const alpacacore::ImageArray& image, std::string_view accept_header, const DeviceCall& call) {
    ImagePayload payload;
    if (accepts_imagebytes(accept_header)) {
        const ImageBytesFormat format = choose_image_bytes_format(image);
        payload.content_type = "application/imagebytes";
        build_image_bytes_payload(image, format, call, payload.body);
    } else {
        payload.content_type = "application/json";
        build_image_array_payload(image, 2, call, payload.body);
    }
    return payload;
}

namespace {

// Frame epochs, one per camera. A camera uses the slot its address hashes to, so the
// table never grows; two cameras in one slot only build a frame more often.
std::array<std::atomic<std::uint64_t>, 64> g_epochs{};

std::atomic<std::uint64_t>& epoch_of(const alpacacore::AlpacaDriver* device) {
    return g_epochs[std::hash<const void*>{}(device) % g_epochs.size()];
}

std::size_t default_unsent_limit() {
    const auto pages = static_cast<std::size_t>(std::max(0L, ::sysconf(_SC_PHYS_PAGES)));
    const auto page_size = static_cast<std::size_t>(std::max(0L, ::sysconf(_SC_PAGESIZE)));
    return std::clamp(pages * page_size / 4, kMinUnsentImageBytes, kMaxUnsentImageBytes);
}

// Admits image builds: one at a time, and none while the encoded images that
// responses still hold reach the limit. A 4 GB Pi holds one frame, its transposed
// copy and the encoded body (about 1.3 GB for a 6000x4000 colour JSON frame) but not two.
class BuildGate {
public:
    // Returns once this build may run. Throws when earlier images fill the limit for
    // the whole wait, so that one slow reader cannot also hold the workers of the others.
    void enter() {
        std::unique_lock<std::mutex> lock(mutex_);
        std::optional<std::chrono::steady_clock::time_point> full_until;
        while (building_ || unsent_ >= limit_) {
            if (unsent_ < limit_) {
                full_until.reset();
                changed_.wait(lock);
                continue;
            }
            const auto now = std::chrono::steady_clock::now();
            if (!full_until) {
                full_until = now + wait_;
            } else if (now >= *full_until) {
                throw alpacacore::AlpacaException(
                    "The server is still sending earlier images to slow clients; ask for the image again",
                    alpacacore::AlpacaError::DriverException);
            }
            changed_.wait_until(lock, *full_until);
        }
        building_ = true;
    }
    void leave() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            building_ = false;
        }
        changed_.notify_all();
    }
    void add_unsent(std::size_t bytes) {
        std::lock_guard<std::mutex> lock(mutex_);
        unsent_ += bytes;
    }
    void remove_unsent(std::size_t bytes) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            unsent_ -= bytes;
        }
        changed_.notify_all();
    }
    void set_limits(std::size_t limit, std::chrono::milliseconds wait) {
        std::lock_guard<std::mutex> lock(mutex_);
        limit_ = limit;
        wait_ = wait;
    }

private:
    std::mutex mutex_;
    std::condition_variable changed_;
    bool building_ = false;
    std::size_t unsent_ = 0;
    std::size_t limit_ = default_unsent_limit();
    std::chrono::milliseconds wait_ = kUnsentImageWait;
};

BuildGate& build_gate() {
    static BuildGate gate;
    return gate;
}

// A finished build, shared by every response that sends it, and counted as unsent
// until the last of them is gone.
struct SharedBuild {
    SharedBuild(ImagePayload payload, std::size_t json_head, bool bytes)
        : content_type(std::move(payload.content_type)),
          body(std::move(payload.body)),
          json_head_len(json_head),
          imagebytes(bytes) {
        build_gate().add_unsent(body.capacity());
    }
    ~SharedBuild() { build_gate().remove_unsent(body.capacity()); }
    SharedBuild(const SharedBuild&) = delete;
    SharedBuild& operator=(const SharedBuild&) = delete;

    const std::string content_type;
    const std::string body;           // encoded with the builder's transaction ids
    const std::size_t json_head_len;  // length of the builder's success_head()
    const bool imagebytes;
};

using BuildKey = std::tuple<const alpacacore::AlpacaDriver*, bool, std::uint64_t>;

// The last build of one key, while a response still holds it.
struct Finished {
    std::string frame_id;
    std::weak_ptr<const SharedBuild> build;
};

std::mutex g_inflight_mutex;
std::map<BuildKey, std::shared_future<std::shared_ptr<const SharedBuild>>> g_inflight;
std::map<BuildKey, Finished> g_finished;

void write_uint32_le(std::string& out, std::size_t offset, std::uint32_t value) noexcept {
    for (unsigned i = 0; i < 4; ++i) {
        out[offset + i] = static_cast<char>((value >> (8 * i)) & 0xFF);
    }
}

// The builder's ImageBytes metadata with this request's transaction ids.
std::string imagebytes_head(const SharedBuild& build, std::uint32_t client_tx_id, std::uint32_t server_tx_id) {
    std::string head = build.body.substr(0, kImageBytesMetadataSize);
    write_uint32_le(head, 8, client_tx_id);
    write_uint32_le(head, 12, server_tx_id);
    return head;
}

// The builder's body with this request's transaction ids: a head of its own and
// the rest of the shared body as the tail, so N GETs of one frame hold it once, not N times.
// The tail aliases the SharedBuild: it keeps the whole build alive and points at its body.
ImagePayload materialize(const std::shared_ptr<const SharedBuild>& build, const DeviceCall& call) {
    if (build->imagebytes) {
        return {build->content_type, imagebytes_head(*build, call.client_tx_id(), call.server_tx_id()),
                std::shared_ptr<const std::string>(build, &build->body), kImageBytesMetadataSize};
    }
    return {build->content_type, call.success_head(), std::shared_ptr<const std::string>(build, &build->body),
            build->json_head_len};
}

}  // namespace

ImageBuildEpoch::ImageBuildEpoch(const alpacacore::AlpacaDriver* device) : device_(device) {
    epoch_of(device_).fetch_add(1);
}
ImageBuildEpoch::~ImageBuildEpoch() { epoch_of(device_).fetch_add(1); }

#ifdef ALPACAHTTP_ENABLE_TEST_HOOKS
void set_unsent_image_limits_for_test(std::size_t limit, std::chrono::milliseconds wait) {
    build_gate().set_limits(limit > 0 ? limit : default_unsent_limit(), limit > 0 ? wait : kUnsentImageWait);
}
#endif

ImagePayload build_shared(const alpacacore::AlpacaDriver* device, const std::string& frame_id,
                          const std::function<alpacacore::ImageArray()>& fetch, std::string_view accept_header,
                          const DeviceCall& call) {
    const bool imagebytes = accepts_imagebytes(accept_header);
    const BuildKey key{device, imagebytes, epoch_of(device).load()};

    std::shared_future<std::shared_ptr<const SharedBuild>> running;
    std::promise<std::shared_ptr<const SharedBuild>> promise;
    {
        std::lock_guard<std::mutex> lock(g_inflight_mutex);
        if (const auto it = g_inflight.find(key); it != g_inflight.end()) {
            running = it->second;
        } else {
            const auto finished = g_finished.find(key);
            if (!frame_id.empty() && finished != g_finished.end() && finished->second.frame_id == frame_id) {
                if (const auto build = finished->second.build.lock()) {
                    return materialize(build, call);
                }
            }
            g_inflight.emplace(key, promise.get_future().share());
        }
    }
    if (running.valid()) {
        return materialize(running.get(), call);  // rethrows the builder's failure
    }

    std::shared_ptr<const SharedBuild> shared;
    try {
        build_gate().enter();
        struct Leave {
            ~Leave() { build_gate().leave(); }
        } leave;
        shared = std::make_shared<const SharedBuild>(alpacahttp::build(fetch(), accept_header, call),
                                                     call.success_head().size(), imagebytes);
    } catch (...) {
        {
            std::lock_guard<std::mutex> lock(g_inflight_mutex);
            g_inflight.erase(key);
        }
        promise.set_exception(std::current_exception());
        throw;
    }
    {
        std::lock_guard<std::mutex> lock(g_inflight_mutex);
        g_inflight.erase(key);
        std::erase_if(g_finished, [](const auto& entry) { return entry.second.build.expired(); });
        g_finished[key] = Finished{frame_id, shared};
    }
    promise.set_value(shared);
    return materialize(shared, call);
}

}  // namespace alpacahttp
