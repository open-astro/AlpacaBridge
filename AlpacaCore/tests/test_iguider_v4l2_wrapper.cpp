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

#include <alpacacore/vendor/ioptron/ioptron_iguider_v4l2_wrapper.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <spawn.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <optional>
#include <string_view>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"

namespace {

using alpacacore::vendor::ioptron::IGuiderV4L2Wrapper;
constexpr std::uint32_t kCaptureAndStream = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
constexpr int kFirstFakeFd = 10'000;
constexpr std::uint32_t kFrameWidth = 2;
constexpr std::uint32_t kFrameHeight = 2;
constexpr std::uint32_t kFrameBytes = kFrameWidth * kFrameHeight * 2;
constexpr std::uint32_t kMapStride = 4096;

int fail(int error) {
    errno = error;
    return -1;
}

struct VideoNode {
    const char* card;
    const char* bus;
    std::uint32_t capabilities;
    std::uint32_t device_caps = 0;
    int query_error = 0;
    bool interrupt_query = false;
    int control_error = 0;
    bool frame_ready = true;
    std::uint32_t bytes_used = kFrameBytes;
    std::uint32_t frame_flags = 0;
    std::uint32_t buffer_count = 2;
    std::optional<std::pair<unsigned long, int>> stream_error = std::nullopt;
    short poll_events = 0;
    int poll_error = 0;
    bool interrupt_poll = false;
    bool fail_second_map = false;
    std::optional<std::uint32_t> dequeue_index = std::nullopt;
};

// Model the V4L2 ownership changes so a missing map, requeue or release is observable.
// The 2x2 format keeps the test frame small enough to assert each Y sample.
struct StreamBuffers {
    struct Buffer {
        std::array<std::uint8_t, kFrameBytes> yuyv{11, 128, 22, 99, 33, 121, 44, 110};
        bool mapped = false;
        bool queued = false;
    };

    std::array<Buffer, 2> buffers;
    std::pair<std::uint32_t, std::uint32_t> requested_size{};
    std::uint32_t requested_buffers = 0;
    int release_requests = 0;
    bool formatted = false;
    bool allocated = false;
    bool streaming = false;

    int ioctl(unsigned long request, void* arg, const VideoNode& node) {
        if (node.stream_error && request == node.stream_error->first) return fail(node.stream_error->second);
        switch (request) {
            case VIDIOC_S_FMT:
                return set_format(*static_cast<v4l2_format*>(arg));
            case VIDIOC_REQBUFS:
                return allocate(*static_cast<v4l2_requestbuffers*>(arg), node.buffer_count);
            case VIDIOC_QUERYBUF:
            case VIDIOC_QBUF:
            case VIDIOC_DQBUF:
                return buffer_request(request, *static_cast<v4l2_buffer*>(arg), node);
            case VIDIOC_STREAMON:
            case VIDIOC_STREAMOFF:
                return set_streaming(*static_cast<const int*>(arg), request == VIDIOC_STREAMON);
            default:
                return fail(EINVAL);
        }
    }

    void* map(std::size_t length, int protection, int flags, off_t offset) {
        if (allocated && length == kFrameBytes && protection == (PROT_READ | PROT_WRITE) && flags == MAP_SHARED &&
            offset >= 0 && offset % kMapStride == 0) {
            const auto index = static_cast<std::size_t>(offset / kMapStride);
            if (index < buffers.size() && !buffers[index].mapped) {
                buffers[index].mapped = true;
                return buffers[index].yuyv.data();
            }
        }
        fail(EINVAL);
        return MAP_FAILED;
    }

    bool all_queued() const {
        return std::ranges::all_of(buffers, [](const Buffer& buffer) { return buffer.queued; });
    }

private:
    int set_format(v4l2_format& format) {
        auto& pixel = format.fmt.pix;
        if (format.type != V4L2_BUF_TYPE_VIDEO_CAPTURE || pixel.pixelformat != V4L2_PIX_FMT_YUYV ||
            pixel.field != V4L2_FIELD_NONE || allocated) {
            return fail(EINVAL);
        }
        requested_size = {pixel.width, pixel.height};
        pixel.width = kFrameWidth;
        pixel.height = kFrameHeight;
        formatted = true;
        return 0;
    }

    int allocate(v4l2_requestbuffers& request, std::uint32_t available) {
        if (request.count == 0) ++release_requests;
        if (!formatted || request.type != V4L2_BUF_TYPE_VIDEO_CAPTURE || request.memory != V4L2_MEMORY_MMAP ||
            streaming || std::ranges::any_of(buffers, [](const Buffer& buffer) { return buffer.mapped; })) {
            return fail(EINVAL);
        }
        if (request.count != 0) requested_buffers = request.count;
        request.count = std::min({request.count, available, static_cast<std::uint32_t>(buffers.size())});
        allocated = request.count != 0;
        if (!allocated) {
            for (auto& buffer : buffers) buffer.queued = false;
        }
        return 0;
    }

    int buffer_request(unsigned long request, v4l2_buffer& buffer, const VideoNode& node) {
        if (!allocated || buffer.type != V4L2_BUF_TYPE_VIDEO_CAPTURE || buffer.memory != V4L2_MEMORY_MMAP) {
            return fail(EINVAL);
        }
        if (request == VIDIOC_DQBUF) {
            if (!streaming) return fail(EINVAL);
            const auto ready = std::ranges::find_if(buffers, [](const Buffer& slot) { return slot.queued; });
            if (!node.frame_ready || ready == buffers.end()) return fail(EAGAIN);
            buffer.index = node.dequeue_index.value_or(static_cast<std::uint32_t>(ready - buffers.begin()));
            buffer.bytesused = node.bytes_used;
            buffer.flags = node.frame_flags;
            ready->queued = false;
            return 0;
        }
        if (buffer.index >= buffers.size()) return fail(EINVAL);
        if (request == VIDIOC_QUERYBUF) {
            buffer.length = kFrameBytes;
            buffer.m.offset = buffer.index * kMapStride;
            return 0;
        }
        auto& slot = buffers[buffer.index];
        if (!slot.mapped || slot.queued) return fail(EINVAL);
        slot.queued = true;
        return 0;
    }

    int set_streaming(int type, bool enabled) {
        if (type != V4L2_BUF_TYPE_VIDEO_CAPTURE || !allocated || (enabled && !all_queued())) return fail(EINVAL);
        streaming = enabled;
        if (!enabled) {
            for (auto& buffer : buffers) buffer.queued = false;
        }
        return 0;
    }
};

class FakeVideoNodes {
public:
    explicit FakeVideoNodes(int first_fd = kFirstFakeFd) : next_fd_(first_fd) {
        REQUIRE(active == nullptr);
        active = this;
    }
    FakeVideoNodes(const FakeVideoNodes&) = delete;
    FakeVideoNodes& operator=(const FakeVideoNodes&) = delete;
    ~FakeVideoNodes() { active = nullptr; }

    int open(std::string_view path, int flags) {
        const auto it = nodes.find(path);
        if (it == nodes.end()) return fail(ENOENT);
        if (flags != (O_RDWR | O_NONBLOCK | O_CLOEXEC)) return fail(EINVAL);
        const int fd = next_fd_++;
        open_nodes_.emplace(fd, OpenNode{.node = &it->second,
                                         .interrupt_query = it->second.interrupt_query,
                                         .interrupt_poll = it->second.interrupt_poll});
        return fd;
    }

    int ioctl(int fd, unsigned long request, void* arg) {
        const auto it = open_nodes_.find(fd);
        if (it == open_nodes_.end()) return fail(EBADF);
        if (arg == nullptr) return fail(EINVAL);
        auto& handle = it->second;
        const auto& node = *handle.node;
        if (request == VIDIOC_S_CTRL) {
            const auto& control = *static_cast<v4l2_control*>(arg);
            if (control.id != V4L2_CID_EXPOSURE_AUTO && control.id != V4L2_CID_EXPOSURE_ABSOLUTE &&
                control.id != V4L2_CID_GAIN) {
                return fail(EINVAL);
            }
            if (node.control_error != 0) return fail(node.control_error);
            handle.last_control = control;
            return 0;
        }
        if (request != VIDIOC_QUERYCAP) return handle.stream.ioctl(request, arg, node);
        if (std::exchange(handle.interrupt_query, false)) return fail(EINTR);
        if (node.query_error != 0) return fail(node.query_error);
        auto& caps = *static_cast<v4l2_capability*>(arg);
        caps = {};
        std::snprintf(reinterpret_cast<char*>(caps.card), sizeof(caps.card), "%s", node.card);
        std::snprintf(reinterpret_cast<char*>(caps.bus_info), sizeof(caps.bus_info), "%s", node.bus);
        caps.capabilities = node.capabilities;
        caps.device_caps = node.device_caps;
        return 0;
    }

    int close(int fd) {
        const auto handle = open_nodes_.find(fd);
        if (handle == open_nodes_.end()) return fail(EBADF);
        if (handle->second.stream.streaming || buffers_mapped(fd)) ++active_closes_;
        open_nodes_.erase(handle);
        return 0;
    }
    bool owns(int fd) const { return open_nodes_.contains(fd); }
    bool handles_closed() const { return open_nodes_.empty(); }
    int active_closes() const { return active_closes_; }
    std::optional<v4l2_control> last_control(int fd) const { return open_nodes_.at(fd).last_control; }
    auto requested_size(int fd) const { return open_nodes_.at(fd).stream.requested_size; }
    const std::vector<int>& poll_timeouts(int fd) const { return open_nodes_.at(fd).poll_timeouts; }
    std::uint32_t requested_buffers(int fd) const { return open_nodes_.at(fd).stream.requested_buffers; }
    int release_requests(int fd) const { return open_nodes_.at(fd).stream.release_requests; }
    int unmap_calls(int fd) const { return open_nodes_.at(fd).unmap_calls; }
    bool buffers_allocated(int fd) const { return open_nodes_.at(fd).stream.allocated; }
    bool buffers_queued(int fd) const { return open_nodes_.at(fd).stream.all_queued(); }
    bool buffers_mapped(int fd) const {
        return std::ranges::any_of(open_nodes_.at(fd).stream.buffers, [](const auto& buffer) { return buffer.mapped; });
    }

    void* map(int fd, std::size_t length, int protection, int flags, off_t offset) {
        const auto handle = open_nodes_.find(fd);
        if (handle == open_nodes_.end()) {
            fail(EBADF);
            return MAP_FAILED;
        }
        if (handle->second.node->fail_second_map && offset == kMapStride) {
            fail(ENOMEM);
            return MAP_FAILED;
        }
        return handle->second.stream.map(length, protection, flags, offset);
    }

    std::optional<int> unmap(void* address, std::size_t length) {
        for (auto& [fd, handle] : open_nodes_) {
            for (auto& buffer : handle.stream.buffers) {
                if (address != buffer.yuyv.data()) continue;
                ++handle.unmap_calls;
                if (length != buffer.yuyv.size() || !buffer.mapped) return fail(EINVAL);
                buffer.mapped = false;
                return 0;
            }
        }
        return std::nullopt;
    }

    int poll(pollfd& descriptor, int timeout) {
        const auto handle = open_nodes_.find(descriptor.fd);
        if (handle == open_nodes_.end()) return fail(EBADF);
        if (descriptor.events != POLLIN || !handle->second.stream.streaming) return fail(EINVAL);
        const auto& node = *handle->second.node;
        handle->second.poll_timeouts.push_back(timeout);
        if (std::exchange(handle->second.interrupt_poll, false)) return fail(EINTR);
        if (node.poll_error != 0) return fail(node.poll_error);
        descriptor.revents = node.poll_events != 0 ? node.poll_events : (node.frame_ready ? POLLIN : 0);
        return descriptor.revents != 0 ? 1 : 0;
    }

    static thread_local FakeVideoNodes* active;
    std::map<std::string_view, VideoNode> nodes;

private:
    int next_fd_;
    int active_closes_ = 0;
    struct OpenNode {
        const VideoNode* node;
        bool interrupt_query;
        bool interrupt_poll;
        std::vector<int> poll_timeouts{};
        int unmap_calls = 0;
        std::optional<v4l2_control> last_control = std::nullopt;
        StreamBuffers stream{};
    };
    std::map<int, OpenNode> open_nodes_;
};

thread_local FakeVideoNodes* FakeVideoNodes::active = nullptr;

struct CloseHandle {
    IGuiderV4L2Wrapper& wrapper;
    int fd;
    ~CloseHandle() { wrapper.close(fd); }
};

}  // namespace

extern "C" int __real_open(const char*, int, ...);
extern "C" int __real_close(int);
extern "C" void* __real_mmap(void*, std::size_t, int, int, int, off_t);
extern "C" int __real_munmap(void*, std::size_t);
extern "C" int __real_poll(pollfd*, nfds_t, int);

extern "C" int __wrap_open(const char* path, int flags, ...) {
    if (std::string_view(path).starts_with("/dev/video")) {
        auto* fake = FakeVideoNodes::active;
        return fake == nullptr ? fail(ENOENT) : fake->open(path, flags);
    }
    if ((flags & O_CREAT) != 0 || (flags & O_TMPFILE) == O_TMPFILE) {
        va_list args;
        va_start(args, flags);
        const auto mode = va_arg(args, mode_t);
        va_end(args);
        return __real_open(path, flags, mode);
    }
    return __real_open(path, flags);
}

extern "C" int __wrap_ioctl(int fd, unsigned long request, ...) {
    auto* fake = FakeVideoNodes::active;
    if (fake == nullptr || (fd < kFirstFakeFd && !fake->owns(fd))) return fail(EBADF);
    va_list args;
    va_start(args, request);
    void* arg = va_arg(args, void*);
    va_end(args);
    return fake->ioctl(fd, request, arg);
}

extern "C" int __wrap_close(int fd) {
    auto* fake = FakeVideoNodes::active;
    if (fd < kFirstFakeFd && (fake == nullptr || !fake->owns(fd))) return __real_close(fd);
    return fake == nullptr ? fail(EBADF) : fake->close(fd);
}

extern "C" void* __wrap_mmap(void* address, std::size_t length, int protection, int flags, int fd, off_t offset) {
    auto* fake = FakeVideoNodes::active;
    if (fd < kFirstFakeFd && (fake == nullptr || !fake->owns(fd))) {
        return __real_mmap(address, length, protection, flags, fd, offset);
    }
    if (fake == nullptr || address != nullptr) {
        fail(EINVAL);
        return MAP_FAILED;
    }
    return fake->map(fd, length, protection, flags, offset);
}

extern "C" int __wrap_munmap(void* address, std::size_t length) {
    if (auto* fake = FakeVideoNodes::active) {
        if (const auto result = fake->unmap(address, length)) return *result;
    }
    return __real_munmap(address, length);
}

extern "C" int __wrap_poll(pollfd* descriptors, nfds_t count, int timeout) {
    auto* fake = FakeVideoNodes::active;
    if (count == 1 && (descriptors[0].fd >= kFirstFakeFd || (fake != nullptr && fake->owns(descriptors[0].fd)))) {
        return fake == nullptr ? fail(EBADF) : fake->poll(descriptors[0], timeout);
    }
    return __real_poll(descriptors, count, timeout);
}

TEST_CASE("FakeIGuiderV4L2Kernel rejects unknown paths and invalid operations", "[ioptron][iguider][v4l2-wrapper]") {
    FakeVideoNodes fake;
    fake.nodes.emplace("/dev/video7", VideoNode{"iGuider", "usb-test", kCaptureAndStream});
    CHECK(::open("/dev/video0", O_RDWR | O_NONBLOCK | O_CLOEXEC) == -1);
    CHECK(errno == ENOENT);
    CHECK(::open("/dev/video7", O_RDONLY) == -1);
    CHECK(errno == EINVAL);
    const int fd = ::open("/dev/video7", O_RDWR | O_NONBLOCK | O_CLOEXEC);
    REQUIRE(fd >= kFirstFakeFd);
    v4l2_capability caps{};
    CHECK(__wrap_ioctl(fd, VIDIOC_G_INPUT, static_cast<void*>(&caps)) == -1);
    CHECK(errno == EINVAL);
    CHECK(__wrap_ioctl(fd, VIDIOC_QUERYCAP, static_cast<void*>(&caps)) == 0);
    CHECK(caps.capabilities == kCaptureAndStream);
    v4l2_requestbuffers buffers{};
    buffers.count = 2;
    buffers.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buffers.memory = V4L2_MEMORY_MMAP;
    CHECK(__wrap_ioctl(fd, VIDIOC_REQBUFS, static_cast<void*>(&buffers)) == -1);
    CHECK_FALSE(fake.buffers_allocated(fd));
    CHECK(::close(fd) == 0);
    CHECK(::close(fd) == -1);
    CHECK(errno == EBADF);
    CHECK(fake.handles_closed());
}

TEST_CASE("iGuider V4L2 wrapper releases a partially configured stream before retrying",
          "[ioptron][iguider][v4l2-wrapper]") {
    using Catch::Matchers::ContainsSubstring;
    FakeVideoNodes fake;
    auto& node = fake.nodes["/dev/video7"];
    node = {"iGuider", "usb-retry", kCaptureAndStream};
    auto& wrapper = IGuiderV4L2Wrapper::instance();
    const int fd = wrapper.open("/dev/video7");
    const CloseHandle close_at_exit{wrapper, fd};

    node.buffer_count = 1;
    CHECK_THROWS_WITH(wrapper.start_stream(fd, kFrameWidth, kFrameHeight),
                      ContainsSubstring("too few capture buffers"));
    CHECK_FALSE(fake.buffers_allocated(fd));

    node.buffer_count = 2;
    for (const auto& [request, name] : {
             std::pair{VIDIOC_S_FMT, "VIDIOC_S_FMT"},
             std::pair{VIDIOC_REQBUFS, "VIDIOC_REQBUFS"},
             std::pair{VIDIOC_QUERYBUF, "VIDIOC_QUERYBUF"},
             std::pair{VIDIOC_QBUF, "VIDIOC_QBUF"},
             std::pair{VIDIOC_STREAMON, "VIDIOC_STREAMON"},
         }) {
        CAPTURE(name);
        node.stream_error.emplace(request, EINVAL);
        CHECK_THROWS_WITH(wrapper.start_stream(fd, kFrameWidth, kFrameHeight), ContainsSubstring(name));
        CHECK_FALSE(fake.buffers_allocated(fd));
        CHECK_FALSE(fake.buffers_mapped(fd));
        CHECK_FALSE(fake.buffers_queued(fd));
    }
    node.stream_error.reset();

    node.fail_second_map = true;
    CHECK_THROWS_WITH(wrapper.start_stream(fd, kFrameWidth, kFrameHeight),
                      ContainsSubstring("mmap of a capture buffer"));
    CHECK_FALSE(fake.buffers_allocated(fd));
    CHECK_FALSE(fake.buffers_mapped(fd));
    node.fail_second_map = false;

    wrapper.start_stream(fd, kFrameWidth, kFrameHeight);
    REQUIRE(fake.buffers_queued(fd));

    int stop_errors = 0;
    const alpacacore::test::CaseLogSink logs(alpacacore::logging::LogLevel::Debug,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message.starts_with("VIDIOC_STREAMOFF failed")) ++stop_errors;
                                             });
    node.stream_error.emplace(VIDIOC_STREAMOFF, EIO);
    CHECK_NOTHROW(wrapper.stop_stream(fd));
    CHECK(stop_errors == 1);
    CHECK_FALSE(fake.buffers_mapped(fd));
    wrapper.close(fd);
    CHECK(fake.handles_closed());
}

TEST_CASE("iGuider V4L2 wrapper distinguishes empty dequeue from link loss and poll errors",
          "[ioptron][iguider][v4l2-wrapper]") {
    using namespace std::chrono_literals;
    using alpacacore::vendor::ioptron::IGuiderDeviceGone;
    using Catch::Matchers::ContainsSubstring;
    FakeVideoNodes fake;
    auto& node = fake.nodes["/dev/video7"];
    node = {"iGuider", "usb-dequeue", kCaptureAndStream};
    auto& wrapper = IGuiderV4L2Wrapper::instance();
    const int fd = wrapper.open("/dev/video7");
    const CloseHandle close_at_exit{wrapper, fd};
    wrapper.start_stream(fd, kFrameWidth, kFrameHeight);
    std::vector<std::uint8_t> luma;

    node.stream_error.emplace(VIDIOC_DQBUF, EAGAIN);
    CHECK_FALSE(wrapper.read_frame(fd, luma, 0ms));
    node.poll_events = POLLPRI;
    CHECK_FALSE(wrapper.read_frame(fd, luma, 0ms));
    node.poll_events = POLLERR;
    CHECK_THROWS_WITH(wrapper.read_frame(fd, luma, 0ms),
                      ContainsSubstring("poll reported an error with no frame ready"));
    node.stream_error.emplace(VIDIOC_DQBUF, ENODEV);
    CHECK_THROWS_AS(wrapper.read_frame(fd, luma, 0ms), IGuiderDeviceGone);
    node.stream_error.emplace(VIDIOC_DQBUF, EINVAL);
    CHECK_THROWS_WITH(wrapper.read_frame(fd, luma, 0ms), ContainsSubstring("VIDIOC_DQBUF"));
    CHECK(luma.empty());

    node.poll_events = POLLIN;
    node.stream_error.emplace(VIDIOC_QBUF, EINVAL);
    CHECK_THROWS_WITH(wrapper.read_frame(fd, luma, 0ms), ContainsSubstring("VIDIOC_QBUF"));

    node.stream_error.reset();
    node.dequeue_index = 2;  // two buffers were allocated, with indices 0 and 1
    const auto luma_before_invalid_index = luma;
    CHECK_THROWS_WITH(wrapper.read_frame(fd, luma, 0ms), ContainsSubstring("VIDIOC_QBUF"));
    CHECK(luma == luma_before_invalid_index);
}

TEST_CASE("iGuider V4L2 wrapper retries an interrupted poll and reports a failed poll",
          "[ioptron][iguider][v4l2-wrapper]") {
    using namespace std::chrono_literals;
    using Catch::Matchers::ContainsSubstring;
    FakeVideoNodes fake;
    auto& node = fake.nodes["/dev/video7"];
    node = {"iGuider", "usb-poll", kCaptureAndStream};
    node.interrupt_poll = true;
    auto& wrapper = IGuiderV4L2Wrapper::instance();
    const int fd = wrapper.open("/dev/video7");
    const CloseHandle close_at_exit{wrapper, fd};
    wrapper.start_stream(fd, kFrameWidth, kFrameHeight);
    const auto [width, height] = fake.requested_size(fd);
    CHECK(width == kFrameWidth);
    CHECK(height == kFrameHeight);
    CHECK(fake.requested_buffers(fd) == 4);

    std::vector<std::uint8_t> luma;
    REQUIRE(wrapper.read_frame(fd, luma, 12ms));
    CHECK(fake.poll_timeouts(fd) == std::vector<int>{12, 12});
    CHECK(luma == std::vector<std::uint8_t>{11, 22, 33, 44});

    node.poll_error = EINVAL;
    CHECK_THROWS_WITH(wrapper.read_frame(fd, luma, 8ms), ContainsSubstring("poll failed"));
    CHECK(fake.poll_timeouts(fd) == std::vector<int>{12, 12, 8});
    CHECK(fake.buffers_queued(fd));
}

TEST_CASE("iGuider V4L2 wrapper lists streaming iGuiders and closes each probed node",
          "[ioptron][iguider][v4l2-wrapper]") {
    FakeVideoNodes fake;
    fake.nodes = {
        {"/dev/video0", {"iGuider first node", "usb-test0", kCaptureAndStream}},
        {"/dev/video1", {"iGuider without streaming", "usb-test1", V4L2_CAP_VIDEO_CAPTURE}},
        {"/dev/video2", {"iGuider failed query", "usb-test2", kCaptureAndStream, 0, EIO}},
        {"/dev/video3", {"IOPTRON IGUIDER", "usb-test3", V4L2_CAP_DEVICE_CAPS, kCaptureAndStream}},
        {"/dev/video8", {"Generic camera", "usb-test8", kCaptureAndStream}},
        {"/dev/video63", {"iGuider last node", "usb-test63", kCaptureAndStream}},
        {"/dev/video64", {"iGuider past the limit", "usb-test64", kCaptureAndStream}},
    };
    const auto found = IGuiderV4L2Wrapper::instance().enumerate();
    REQUIRE(found.size() == 3);
    CHECK(found.at(0).path == "/dev/video0");
    CHECK(found.at(1).path == "/dev/video3");
    CHECK(found.at(1).card == "IOPTRON IGUIDER");
    CHECK(found.at(1).bus_info == "usb-test3");
    CHECK(found.at(2).path == "/dev/video63");
    CHECK(fake.handles_closed());
}

TEST_CASE("iGuider V4L2 wrapper accepts descriptor zero in discovery and on open", "[ioptron][iguider][v4l2-wrapper]") {
    FakeVideoNodes fake(0);
    fake.nodes.emplace("/dev/video0", VideoNode{"iGuider", "usb-fd-zero", kCaptureAndStream});
    auto& wrapper = IGuiderV4L2Wrapper::instance();

    SECTION("discovery includes the node opened on descriptor zero") {
        const auto found = wrapper.enumerate();
        REQUIRE(found.size() == 1);
        CHECK(found.front().path == "/dev/video0");
    }
    SECTION("opening a configured node returns descriptor zero") {
        const int fd = wrapper.open("/dev/video0");
        wrapper.close(fd);
        CHECK(fd == 0);
    }
    CHECK(fake.handles_closed());
}

TEST_CASE("iGuider V4L2 wrapper validates pinned nodes and retries an interrupted query",
          "[ioptron][iguider][v4l2-wrapper]") {
    using alpacacore::vendor::ioptron::IGuiderDeviceGone;
    using Catch::Matchers::ContainsSubstring;
    FakeVideoNodes fake;
    fake.nodes = {
        {"/dev/video0", {"Generic camera", "usb-foreign", kCaptureAndStream}},
        {"/dev/video1", {"iGuider display", "usb-display", V4L2_CAP_VIDEO_OUTPUT | V4L2_CAP_STREAMING}},
        {"/dev/video2", {"iGuider gone", "usb-gone", kCaptureAndStream, 0, ENODEV}},
        {"/dev/video3", {"iGuider query failure", "usb-error", kCaptureAndStream, 0, EINVAL}},
        {"/dev/video4", {"iGuider", "usb-iguider", kCaptureAndStream, 0, 0, true}},
    };
    auto& wrapper = IGuiderV4L2Wrapper::instance();
    CHECK_THROWS_WITH(wrapper.open("/dev/video0"), ContainsSubstring("is not an iOptron iGuider"));
    CHECK_THROWS_WITH(wrapper.open("/dev/video1"), ContainsSubstring("is not a V4L2 streaming capture device"));
    CHECK_THROWS_AS(wrapper.open("/dev/video2"), IGuiderDeviceGone);
    CHECK_THROWS_WITH(wrapper.open("/dev/video3"), ContainsSubstring("VIDIOC_QUERYCAP"));
    CHECK_THROWS_WITH(wrapper.open("/dev/video5"), ContainsSubstring("open of /dev/video5"));
    REQUIRE(fake.handles_closed());

    const int fd = wrapper.open("/dev/video4");
    wrapper.close(fd);
    CHECK(fd >= kFirstFakeFd);
    CHECK(fake.handles_closed());
    CHECK_NOTHROW(wrapper.close(fd));
}

TEST_CASE("iGuider V4L2 wrapper sends raw control IDs and reports kernel errors", "[ioptron][iguider][v4l2-wrapper]") {
    using alpacacore::vendor::ioptron::IGuiderControl;
    using alpacacore::vendor::ioptron::IGuiderDeviceGone;
    using Catch::Matchers::ContainsSubstring;
    FakeVideoNodes fake;
    auto& node = fake.nodes["/dev/video7"];
    node = {"iGuider", "usb-control", kCaptureAndStream};
    auto& wrapper = IGuiderV4L2Wrapper::instance();
    const int fd = wrapper.open("/dev/video7");
    const CloseHandle close_at_exit{wrapper, fd};

    wrapper.set_control(fd, IGuiderControl::AutoExposure, 1);
    REQUIRE(fake.last_control(fd));
    CHECK(fake.last_control(fd)->id == V4L2_CID_EXPOSURE_AUTO);
    CHECK(fake.last_control(fd)->value == 1);
    wrapper.set_control(fd, IGuiderControl::ExposureAbsolute, 14);
    CHECK(fake.last_control(fd)->id == V4L2_CID_EXPOSURE_ABSOLUTE);
    CHECK(fake.last_control(fd)->value == 14);
    wrapper.set_control(fd, IGuiderControl::Gain, 96);
    CHECK(fake.last_control(fd)->id == V4L2_CID_GAIN);
    CHECK(fake.last_control(fd)->value == 96);

    node.control_error = EINVAL;
    CHECK_THROWS_WITH(wrapper.set_control(fd, IGuiderControl::AutoExposure, 1), ContainsSubstring("auto_exposure=1"));
    CHECK_THROWS_WITH(wrapper.set_control(fd, IGuiderControl::ExposureAbsolute, 14),
                      ContainsSubstring("exposure_time_absolute=14"));
    CHECK_THROWS_WITH(wrapper.set_control(fd, IGuiderControl::Gain, 96), ContainsSubstring("gain=96"));
    CHECK_THROWS_WITH(wrapper.set_control(fd, static_cast<IGuiderControl>(255), 96), ContainsSubstring("control=96"));
    for (const int error : {EIO, ENXIO, ENODEV, EBADF}) {
        CAPTURE(error);
        node.control_error = error;
        CHECK_THROWS_AS(wrapper.set_control(fd, IGuiderControl::Gain, 96), IGuiderDeviceGone);
    }
    wrapper.close(fd);
    CHECK_THROWS_WITH(wrapper.set_control(fd, IGuiderControl::Gain, 96), ContainsSubstring("handle is not open"));
}

TEST_CASE("iGuider V4L2 wrapper copies luma and requeues partial frames before releasing buffers",
          "[ioptron][iguider][v4l2-wrapper]") {
    using namespace std::chrono_literals;
    using Catch::Matchers::ContainsSubstring;
    FakeVideoNodes fake;
    auto& node = fake.nodes["/dev/video7"];
    node = {"iGuider", "usb-stream", kCaptureAndStream};
    auto& wrapper = IGuiderV4L2Wrapper::instance();
    const int fd = wrapper.open("/dev/video7");
    const CloseHandle close_at_exit{wrapper, fd};
    std::vector<std::uint8_t> luma;

    CHECK_THROWS_WITH(wrapper.read_frame(fd, luma, 1ms), ContainsSubstring("iGuider is not streaming"));
    CHECK_THROWS_WITH(wrapper.start_stream(fd, kFrameWidth + 1, kFrameHeight),
                      ContainsSubstring("did not accept YUYV"));
    CHECK_FALSE(fake.buffers_allocated(fd));
    wrapper.start_stream(fd, kFrameWidth, kFrameHeight);
    REQUIRE(fake.buffers_allocated(fd));
    REQUIRE(fake.buffers_queued(fd));

    node.frame_ready = false;
    CHECK_FALSE(wrapper.read_frame(fd, luma, 1ms));
    CHECK(luma.empty());
    node.frame_ready = true;
    REQUIRE(wrapper.read_frame(fd, luma, 1ms));
    CHECK(luma == std::vector<std::uint8_t>{11, 22, 33, 44});
    CHECK(fake.buffers_queued(fd));

    node.bytes_used = kFrameBytes - 2;
    CHECK_FALSE(wrapper.read_frame(fd, luma, 1ms));
    CHECK(luma == std::vector<std::uint8_t>{11, 22, 33, 44});
    CHECK(fake.buffers_queued(fd));
    node.bytes_used = kFrameBytes;
    node.frame_flags = V4L2_BUF_FLAG_ERROR;
    CHECK_FALSE(wrapper.read_frame(fd, luma, 1ms));
    CHECK(fake.buffers_queued(fd));

    wrapper.stop_stream(fd);
    CHECK_FALSE(fake.buffers_allocated(fd));
    CHECK_FALSE(fake.buffers_queued(fd));
    CHECK_THROWS_WITH(wrapper.read_frame(fd, luma, 1ms), ContainsSubstring("iGuider is not streaming"));
    const int unmaps_after_stop = fake.unmap_calls(fd);
    const int releases_after_stop = fake.release_requests(fd);
    wrapper.stop_stream(fd);
    CHECK(fake.unmap_calls(fd) == unmaps_after_stop);
    CHECK(fake.release_requests(fd) == releases_after_stop);

    wrapper.start_stream(fd, kFrameWidth, kFrameHeight);
    CHECK(fake.buffers_queued(fd));
    wrapper.close(fd);
    CHECK(fake.handles_closed());
}

TEST_CASE("iGuider V4L2 wrapper stops and closes a live stream at process exit", "[ioptron][iguider][v4l2-wrapper]") {
    constexpr const char* child_mode = "ALPACABRIDGE_TEST_IGUIDER_EXIT_CHILD";
    if (std::getenv(child_mode) != nullptr) {
        // The check runs after the wrapper destructor and before the fake is destroyed.
        static FakeVideoNodes fake;
        fake.nodes.emplace("/dev/video7", VideoNode{"iGuider", "usb-exit", kCaptureAndStream});
        REQUIRE(std::atexit([] {
                    if (!fake.handles_closed() || fake.active_closes() != 0) std::_Exit(EXIT_FAILURE);
                }) == 0);
        auto& wrapper = IGuiderV4L2Wrapper::instance();
        const int fd = wrapper.open("/dev/video7");
        wrapper.start_stream(fd, kFrameWidth, kFrameHeight);
        CHECK(fake.buffers_queued(fd));
        return;
    }

    // An exec starts a fresh singleton even when earlier cases already used it.
    char program[] = "/proc/self/exe";
    char name[] = "iGuider V4L2 wrapper stops and closes a live stream at process exit";
    char reporter_flag[] = "--reporter";
    char reporter[] = "compact";
    std::array<char*, 5> arguments{program, name, reporter_flag, reporter, nullptr};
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
