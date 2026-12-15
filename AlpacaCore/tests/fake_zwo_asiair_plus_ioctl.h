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

// The ioctl() side of the ZWO ASIAIR Plus (RK3568) switch, for every test that drives it (issue #1862) and for its
// fake ConformU host (conformu_switch_factories.h, #2697): the calls of PwmGpioMiscBackend. The driver cases run that
// real backend, so zwo_asiair_stubs.cpp defines ioctl(); the backend linked into the binary calls it instead of
// libc's. The stub acts only on its own device file and forwards everything else to the real call (RTLD_NEXT). The
// definition lives in that one .cpp, beside the libgpiod stub of fake_zwo_asiair_gpiod.h (the header there says why).
//
// The stub plays one of two kernel modules on the device named by ioctl_stub().path (StubDeviceFile sets one up),
// chosen by ioctl_stub().module (pwm_gpio.h has both numberings):
// - StubModule::Legacy, ZWO's stock pwm_gpio.ko as the legacy decode sees it: answers PWM_GPIO_SET_MODE,
//   PWM_GPIO_ENABLE and PWM_GPIO_SET_LEVEL and records each SET_LEVEL. Raw SET_LEVEL polarity is the legacy path's:
//   0 = ON, 1 = OFF. PWM_GPIO_GET_LEVEL answers stock's last-write cache (the index's last raw SET_LEVEL, 0 before
//   one), not a pad: what makes GET_LEVEL useless on stock (zwo.instructions.md).
// - StubModule::Compat, the OpenAstro image's pwm_gpio_compat (corrected numbering, from its disassembly): answers
//   every 'C' ioctl on the device. PWM_GPIO_ABI_SET_MODE takes index 0..11 and mode 1 or 2, else EINVAL;
//   PWM_GPIO_ABI_SET_LEVEL takes index 0..11, else EINVAL, records the level (1 = ON, 0 = OFF) and drives that
//   index's pad; PWM_GPIO_ABI_GET_LEVEL takes index 0..11, else EINVAL, and answers the pad (`pad`, `default_pad`
//   for one never set: 1, the ports on as a board boots them); every other command, the legacy codes among them, is
//   refused with EINVAL and recorded in `refused`.
// The backend picks its numbering from the device's sysfs driver link (detect_pwm_gpio_abi), which a StubDeviceFile
// models with a fake /sys/dev/char tree passed through create_zwo_asiair_plus_switch's sysfs overload. A plain temp
// file is not a character device, so a compat case opens /dev/null (`char_device`), which any user can open.
//
// KNOWN PARITY GAPS (prefer closing a gap):
// - Legacy: every ioctl but those four goes to the real ioctl() and fails on a plain file (ENOTTY), and the
//   stub accepts the legacy SET_LEVEL code before SET_MODE and ENABLE. The field-validated stock stream always sends
//   those two first; what stock does otherwise is unverified under the corrected numbering (pwm_gpio.h). The legacy
//   cases pin the order instead (set_modes, enables, calls).
// - Compat, harsher than the module: the real one answers LEVEL_GET (the legacy SET_MODE code), GET_CONFIG,
//   SET_CONFIG, PWM_ENABLE and PWM_DISABLE (the legacy ENABLE code), and ENOTTY for an unknown 'C' code; the stub
//   refuses all of them with EINVAL, since the GPIO path must send none. It does not model the module's PWM, its
//   index 2 input line (SET_LEVEL there is EPERM; on the RK3568 rig GET_LEVEL there is EINVAL, the button line being
//   disabled) or SET_MODE(GPIO) stopping a running PWM. A pad holds whatever a test or a SET_LEVEL put there, so a
//   test can make GET_LEVEL answer a value the module never would (a negative or a 2).
// - The compat device is /dev/null, not a 10:55 misc node; the sysfs tree is keyed by its real major:minor.

#include <atomic>
#include <cerrno>
#include <condition_variable>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace alpacacore::test {

// ---- ioctl (ASIAIR Plus RK3568) ----

// Which kernel module the ioctl stub plays (comment at the top of this file).
enum class StubModule : std::uint8_t { Legacy, Compat };

// The command codes the stub knows (pwm_gpio.h; the tests do not include that header).
inline constexpr unsigned long kLegacySetLevel = 0x40084302UL;  // PWM_GPIO_SET_LEVEL (legacy decode)
inline constexpr unsigned long kLegacyEnable = 0x40044306UL;    // PWM_GPIO_ENABLE (legacy decode)
inline constexpr unsigned long kLegacySetMode = 0x40084307UL;   // PWM_GPIO_SET_MODE (legacy decode)
inline constexpr unsigned long kAbiSetMode = 0x40084302UL;      // PWM_GPIO_ABI_SET_MODE
inline constexpr unsigned long kAbiPwmEnable = 0x40044305UL;    // PWM_GPIO_ABI_PWM_ENABLE
inline constexpr unsigned long kAbiSetLevel = 0x40084308UL;     // PWM_GPIO_ABI_SET_LEVEL
inline constexpr unsigned long kGetLevel = 0x80084301UL;        // PWM_GPIO_GET_LEVEL = PWM_GPIO_ABI_GET_LEVEL

// One ioctl the stub answered or refused.
struct IoctlCall {
    unsigned long request = 0;
    std::int32_t index = -1;  // the argument's first field (every command's is the kernel index)
    std::int32_t value = 0;   // its second field for a {index, level} or {index, mode} argument (GET_LEVEL: the
                              // level answered), else 0
    bool refused = false;     // answered -1 (EINVAL)
    bool operator==(const IoctlCall&) const = default;
};

struct IoctlStub {
    std::mutex m;
    std::condition_variable cv;
    std::string path;                                 // stub device file; empty = inactive
    StubModule module = StubModule::Legacy;           // the module the stub plays on `path`
    std::vector<std::int32_t> levels;                 // raw level of each accepted SET_LEVEL, in order
    std::map<std::int32_t, std::int32_t> last_level;  // kernel index -> raw level of its last SET_LEVEL
    int off_writes = 0;                               // logical OFF SET_LEVELs: raw 1 on Legacy, raw 0 on Compat
    int requests = 0;                                 // every stubbed ioctl, refused ones and reads included
    std::vector<std::int32_t> set_modes;              // Legacy: kernel index of each SET_MODE, in order
    std::vector<std::int32_t> enables;                // Legacy: kernel index of each ENABLE, in order
    std::vector<IoctlCall> calls;                     // every stubbed ioctl, in order
    std::vector<unsigned long> refused;               // Compat: the request code of each refused ioctl
    std::map<std::int32_t, std::int32_t> pad;         // Compat: kernel index -> its pad, as SET_LEVEL or a test left it
    std::int32_t default_pad = 1;                     // Compat: the pad of an index `pad` does not name
    unsigned long fail_request = 0;  // a request answered -1 (fail_errno) with no effect; 0 = none (#2895)
    int fail_errno = EIO;            // the errno of a failed request
    std::int32_t fail_index = -1;    // fail_request fails on this kernel index only; -1 = every index
    std::atomic<std::int64_t> get_level_hold_ms{0};  // a GET_LEVEL of kernel index 4 waits this long (connect_hold)
};

// The ioctl calls that write: everything in @p calls but GET_LEVEL reads.
std::vector<IoctlCall> writes_in(const std::vector<IoctlCall>& calls);

IoctlStub& ioctl_stub();

// What a StubDeviceFile stands for.
struct StubDeviceOptions {
    StubModule module = StubModule::Legacy;
    // Open /dev/null, a character device, instead of a temp file: detect_pwm_gpio_abi reads sysfs only for one.
    bool char_device = false;
    // The driver the fake sysfs tree's <major>:<minor>/device/driver link names; empty = no link. A plain temp file
    // gets its entry under 0:0, its st_rdev.
    std::string sysfs_driver;
};

// The OpenAstro mainline image: pwm_gpio_compat behind a character device.
StubDeviceOptions compat_device();

// Points the ioctl stub at a fresh device for one case (a temp file, or /dev/null), with a fake /sys/dev/char tree;
// restores the stub (Legacy, inactive) and removes the files it made on exit.
class StubDeviceFile {
public:
    StubDeviceFile();
    explicit StubDeviceFile(const StubDeviceOptions& options);
    ~StubDeviceFile();
    StubDeviceFile(const StubDeviceFile&) = delete;
    StubDeviceFile& operator=(const StubDeviceFile&) = delete;

    // How many of this process's file descriptors are open on the stub device, beyond those open when it was made
    // (stdin may be /dev/null).
    int open_fds() const;

    // The fake /sys/dev/char root, for create_zwo_asiair_plus_switch(number, config, sysfs_root()).
    const std::string& sysfs_root() const { return sysfs_root_; }

    char path[64] = "/tmp/asiair-plus-stub-XXXXXX";

private:
    int count_fds() const;

    bool char_device_ = false;
    int baseline_fds_ = 0;
    std::string sysfs_root_;
};

}  // namespace alpacacore::test
