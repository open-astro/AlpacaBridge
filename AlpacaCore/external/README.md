# Vendor SDKs Directory

This directory contains vendor SDKs required to build vendor-specific drivers for AlpacaCore.

## Quick Start

1. **Download the vendor SDK** from the vendor's official website
2. **Read the SDK root** that vendor's `src/vendors/<vendor>/CMakeLists.txt` sets and hard-fails on. Nothing searches for the SDK: the path is literal and its shape differs per vendor. Most vendors keep the extracted folder as a level of its own (`external/ZWO/ASI_Camera_SDK/`, `external/QHY/sdk_linux_arm64/`, `external/ToupTek/toupcamsdk/`, `external/Altair/altaircamsdk/`, `external/PlayerOne/PlayerOne_Camera_SDK_Linux/`); SVBONY does not: `SVB_SDK_ROOT` is `external/SVBONY/` itself, and CMake looks for `external/SVBONY/include/SVBCameraSDK.h` and `external/SVBONY/lib/`, one level below that root
3. **Extract the SDK archive** so that its contents land at exactly that root
   - Two-level vendors: place the vendor-named folder under `external/<Vendor>/`
   - SVBONY: place the archive's `include/`, `lib/` and the rest directly in `external/SVBONY/`, with no extra folder level
   - Use the SDK structure exactly as provided by the vendor below that root
4. **Build with vendor support**:
   ```bash
   mkdir build && cd build
   cmake .. -DALPACACORE_ENABLE_<VENDOR>=ON
   cmake --build . --parallel
   ```

**For a comprehensive driver development guide, see [docs/development.md](../../docs/development.md#building-drivers)**

## Important Notes

- **Vendor SDK files are typically NOT tracked in Git** - binaries, libraries, headers, and other SDK files are excluded from version control by default
- **Vendored exceptions**: If a vendor license allows, a **minimal subset** (headers + platform libraries) may be committed under `external/` to make builds turnkey
- **CodeQL does not scan this directory** (`paths-ignore` in `.github/codeql/codeql-config.yml`). Do not put first-party C/C++ here; it would go unanalysed
- **Documentation files ARE tracked** - markdown files (`.md`), README files, and `.gitkeep` files in this directory are tracked in Git
- The `.gitignore` file is configured to exclude SDK files while allowing documentation to be tracked, with explicit allowlists for vendored SDK subsets

## What's Tracked vs. Not Tracked

### Tracked in Git
- `README.md` files (this file and any vendor-specific READMEs)
- Markdown documentation files (`.md`) in this directory and subdirectories
- `.gitkeep` files (if used to preserve empty directories)
- Vendored SDK subsets (only when explicitly allowlisted in `.gitignore`)

### Not tracked in Git
- Vendor SDK binaries (`.dylib`, `.so`, `.dll`, `.a`, `.lib`) unless explicitly allowlisted
- SDK header files (`.h`, `.hpp`) unless explicitly allowlisted
- SDK source files (`.c`, `.cpp`)
- SDK example code
- Any other vendor-provided SDK files

This keeps the repository clean while allowing important documentation to be version controlled.

## Example: ZWO SDK

The ZWO SDK is vendored as a minimal subset in `external/ZWO/ASI_Camera_SDK/`, so
no manual download is required for standard builds. If you need to update the
SDK version, replace only the allowlisted files and keep the set minimal.

Every vendored binary has its sha256 in [`SHA256SUMS`](SHA256SUMS), and CI fails
when a file and its line differ (issue #2633). After an SDK bump, check the new
files against the vendor's download, then run
`python3 scripts/check_vendor_binaries.py --write` and commit `SHA256SUMS` with
the new files.

ZWO CAA and EAF SDK subsets are vendored in `external/ZWO/CAA/` and `external/ZWO/EAF/`
for the rotator and focuser drivers.

## Building Drivers

For complete instructions on building vendor-specific drivers:

- **See [Driver Development Guide](../../docs/development.md#building-drivers)** for:
  - Three-layer architecture overview
  - Step-by-step driver implementation
  - CMake configuration
  - Testing your driver
  - Troubleshooting

- **AI-Assisted Development**: Point your AI assistant at the Driver Development Guide for patterns and examples

## License Compliance

**Important**: Vendor SDKs are subject to their own licenses. Ensure you:

- Review and comply with each vendor's SDK license
- Do not redistribute SDK files without proper authorization
- Document any license requirements in your driver implementation

AlpacaBridge itself is AGPL-3.0-or-later with an additional permission (GPLv3
§7) allowing it to be combined with these proprietary vendor SDKs and conveyed
— see the vendor-SDK linking exception appended to the repository `LICENSE`.
That exception covers *AlpacaBridge's* side of the combination only; each SDK's
own redistribution terms still apply to the SDK files themselves.

### Vendored SDK provenance and license status

| Vendor SDK | Written license in tree | Status |
|------------|------------------------|--------|
| ZWO (ASI/EAF/EFW/CAA) | MIT (`license.txt` in the SDK tree) | Redistribution and linking fully permitted |
| Player One (camera + filter wheel) | Vendor `license.txt` ("develop any products without any restrictions", keep the notice) | Permitted with notice retained |
| QHY | None for `libqhyccd` itself; bundled Cypress `fxload` loader is GPL-2 (`COPYING` in the SDK) | Redistributed unmodified, as downloaded from QHY's official SDK page, for turnkey device support |
| ToupTek | None in the vendored subset | Redistributed unmodified, as downloaded from ToupTek's official SDK page, for turnkey device support |
| Altair (camera) | MIT (`license.txt` in the SDK tree, text from Altair Support) | Redistribution and linking permitted with the notice retained; SDK from Altair's download (altairastro.help, login required), version 60.31589.20260531 |
| SVBONY | None (`readme.txt` is a changelog) | Redistributed unmodified, as downloaded from SVBONY's official SDK page, for turnkey device support |
| libgpiod (source tarball) | LGPL-2.1-or-later library, GPL-2.0-or-later tools (`LICENSES/` in the tarball) | Unmodified upstream source tarball, built at package build time for the GPIO switch drivers |
| libgphoto2 (source tarball) | LGPL-2.1-or-later library, some camlibs GPL-2.0-or-later (`COPYING` files in the tarball) | Unmodified upstream source tarball (sha256 pinned in `scripts/build_bundled_gphoto.sh`), built at package build time into a private prefix for the gphoto camera driver |
| stb (`stb_image.h`, `stb_image_write.h`) | MIT or public domain (Unlicense), the author's choice (`external/stb/LICENSE`, the text at the end of each file) | Two single-file headers from nothings/stb, unmodified at pinned commits (`external/stb/README.md`; CMake checks the sha256 of `stb_image.h`). `stb_image.h` decodes the allsky JPEG frames; `stb_image_write.h` only makes test frames. No binaries |
| WandererAstro (docs only) | None — vendor-authored serial-protocol doc + user manual | Redistributed unmodified as a driver-development reference; no SDK binaries |
| Astroasis (docs only) | None found in the installer | `external/oasisastro/README.md` is a protocol reference reverse-engineered (decompilation/disassembly) from the vendor's public ASCOM installer. The installer itself is not committed (`*.exe` is gitignored) — it was only an analysis input. The driver speaks the USB HID protocol directly via `hidapi`; no vendor SDK binary is extracted, redistributed, or linked. |
| OnStep (docs only) | GPL-3.0-or-later, Copyright (C) 2021-2026 Howard Dutton (`external/OnStep/LICENSE`, from OnStepX) | OnStepX's command reference (`external/OnStep/COMMAND_REFERENCE.md`), unmodified at a pinned commit (`external/OnStep/README.md`); GPL-3.0 is compatible with this repository's AGPL-3.0. No firmware or binaries |
| Protocol docs: Bisque, Celestron, iOptron, Losmandy, SynScan, ZWO mounts (docs only) | None — vendor-authored protocol references, converted to Markdown | Redistributed as driver-development references; no SDK binaries, drivers speak the documented protocols directly |
| Alnitak (docs only) | None: `external/Alnitak/Alnitak-generic-commands.md` is a protocol summary written in our own words | Driver-development reference from Optec's published command list and the behaviour of the ArduinoFlatBox sketch; no SDK binaries and no vendor, sketch or INDI code |
| Rainbow Astro (docs only) | None: `external/RainbowAstro/RST-protocol.md` is a protocol summary written in our own words | Driver-development reference from the behaviour of the vendor's HUBO-i ASCOM driver and the vendor protocol PDFs; no SDK binaries and no vendor, INDI or INDIGO code |

The QHY/ToupTek/SVBONY subsets carry no written redistribution grant from the
vendor; they are vendored unmodified from the vendors' public SDK downloads so
builds are turnkey. If any vendor objects, the subset will be removed and that
vendor's driver will return to download-the-SDK-yourself builds. Decision
(issue #1758): no written permission is requested; the subsets stay on this basis.

The ToupTek `libtoupcam.so` and Altair `libaltaircam.so` (arm64 glibc builds)
carry a private, statically linked libusb of unknown version: neither lists
`libusb` in its `NEEDED` entries, and both contain the `libusb_init` /
`libusb_open` error strings. `apt upgrade` never patches that copy, unlike the
system libusb the other camera SDKs load. Exposure needs a malicious or faulty USB
device on the host. ToupTek has not been asked for the embedded version or a
build against the system libusb (issue #1758).

The SVBONY static archive `libSVBCameraSDK.a` also defines `libusb_init`,
`libusb_open` and `libusb_get_version`. Unlike the two shared libraries above,
it is linked into the daemon, and `--exclude-libs` hides its symbols from other
vendors' libraries (#1211).

## Additional Resources

- [Driver Development Guide](../../docs/development.md#building-drivers) - Complete guide to building drivers
- [Architecture Guide](../../docs/architecture.md) - AlpacaCore architecture overview
- [Building Guide](../../docs/development.md#build-and-run) - Build instructions
