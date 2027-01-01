# AlpacaBridge Supported Drivers

<img src="docs/image/ab.png" alt="AlpacaBridge logo" width="420">

## Updated 2026-12-28
This document lists all hardware vendors and device types that are verified to work with AlpacaBridge.

## Contents

- [General Notes](#general-notes)
- [Camera Drivers](#camera-drivers)
- [CoverCalibrator Drivers](#covercalibrator-drivers)
- [Dome Drivers](#dome-drivers)
- [FilterWheel Drivers](#filterwheel-drivers)
- [Focuser Drivers](#focuser-drivers)
- [ObservingConditions Drivers](#observingconditions-drivers)
- [Rotator Drivers](#rotator-drivers)
- [SafetyMonitor Drivers](#safetymonitor-drivers)
- [Switch Drivers](#switch-drivers)
- [Telescope Drivers](#telescope-drivers)

## General Notes

- **ConformU Verification**: All drivers listed below have been tested and verified using the ConformU tool to ensure full compliance with the ASCOM Alpaca API specification.
- **Driver Status**: Only drivers that have been verified with ConformU are listed. Additional drivers may be in development but are not included until they pass ConformU verification.
- **Fake-only report**: The `ConformU fake` workflow (`.github/workflows/conformu-fake.yml`, artifact `conformu-fake-skywatcher`; it runs on PRs that touch a run row's driver or fake, the fake server, the device interfaces or the HTTP layer, and then only the rows those files reach, nightly on `main` and on demand, not on every PR) runs ConformU against a simulated Sky-Watcher mount, over UDP (`FakeSkyWatcherMount`) and over a serial motor board (`FakeSkyWatcherSerialBoard`, artifact `conformu-fake-skywatcher-telescope-fake_skywatcher_serial_board`), the iOptron HAE16 mount (`FakeIoptronMount` in its ConformU mode, whose GOTO, Park, tracking and pulses come from the shared `FakeMountMotionModel`), the ZWO EAF, OnStepX, iOptron iEAF and iFR, QHY Q-Focuser, Celestron focus motor, Astroasis Oasis, ToupTek AAF and SVBONY SV242 focusers, the ZWO EFW, QHYCFW3, QHY integrated CFW (on the camera's handle), Player One Phoenix, iOptron iEFW, WandererAstro SFW and ToupTek AFW filter wheels, the ZWO ASI, ToupTek and Altair, QHY, Player One, SVBONY, iOptron iCAM (the Player One driver), iOptron iGuider and GPhoto (Nikon D5300) cameras, the ZWO CAA, OnStepX, iOptron iFR and WandererRotator Mini rotators, the Deep Sky Dad FP2, the Gemini Cover Lite, v2 and Pro flat panels, the PrimaLuceLab GIOTTO and WandererCover V4 Pro, the OnStepX auxiliary-feature, iOptron iMate PowerBox, Gemini Power & Data Hub, ToupTek StellaVita, ToupTek camera thermal, Player One thermal, ZWO dew heater, ASIAIR Pro, ASIAIR Plus (RK3568) and SVBONY SV241 Pro switches, and the Remote Alpaca, WeeWX, OpenWeather and Open-Meteo ObservingConditions over their fakes (the Remote Alpaca one over a scripted upstream, `AlpacaUpstreamScript`, and the WeeWX and OpenWeather ones over a scripted JSON reply through `FakeHttpClient`); the reports are committed under each vendor's `AlpacaCore/conformu/<Vendor>/Fake/`. It checks the driver and the HTTP layer with no hardware and is not hardware validation; no row below depends on it.
- **Adding New Drivers**: New driver support can be added by implementing the appropriate driver interface. See the [Development Guide](docs/development.md) for details. All drivers must pass ConformU verification before being added to this list.

- **Connection Types**:
  - **Ethernet**: Network-based connection (TCP/IP)
  - **USB/Serial**: USB-to-serial adapter or direct serial connection

- **Linux Notes**:
  - **Debian 13 (Trixie) on arm64**: AlpacaBridge is built and validated on arm64 only (Raspberry Pi 3B+/4/5, Rockchip SBCs, OrangePi, iOptron iMate). All drivers have been tested using Debian 13 on arm64 with ConformU v4.2.1 (original drivers), v4.3.0, v4.4.0, v4.5.0 (see the timing caveat below — treat its timing records as suspect), v4.5.1, v4.5.2-rc.1, v4.5.2, v4.5.3, v4.6.0-rc.1 or v4.6.0 (newer drivers). Four reports were instead run from an x86-64 ConformU client over the LAN: Celestron Focus Motor 94155 and 94155-A (Windows 11), and Gemini Astro Automatic FlatPanel v2 and ZWO ASI585MC Pro (Linux Mint 22.3, ConformU 4.5.0). As new ConformU versions are released this will be adjusted.
  - **Avoid ConformU 4.5.0 on arm64**: that release was published without `PublishReadyToRun`, causing spurious "OUTSIDE FAST RESPONSE TIME TARGET" failures on the first Camera-device member of each response type (`CameraState`, `CameraXSize`, `SensorType`) — reproducible on this rig with every vendor's camera driver tried (ToupTek and ZWO), not a real regression. Treat **every** 4.5.0 timing record in this file as suspect -- there are a dozen and more, across cameras, wheels, focusers and mounts, so no list here would stay honest. They all predate the JIT cost being understood, and a clean timing result on 4.5.0 is not evidence of a real pass -- it usually means the first-use penalty had already been paid earlier in the same process, and for some member types (the enum-typed mount members) a warm re-run does not clear it at all. Their error and issue counts stand; only the timing verdicts are in doubt, and re-validation on 4.5.1 is what settles one. Fixed upstream in 4.5.1 ([ConformU#31](https://github.com/ASCOMInitiative/ConformU/issues/31)). The project standard is now 4.6.0-rc.1 (build 56430, a GitHub pre-release; its rig runs are recorded here). Its camera run is the ZWO ASI6200MM Pro and its dew heater switch, 2026-11-01, and its telescope run the iOptron HAE29C EQ, 2026-11-04 (USB, 0 errors / 0 issues / 0 timing violations), so the rig check is complete. The previous standard, 4.5.3 (build 56334), had its camera run on the ToupTek ATR2600M and GPCMOS01200KPF, 2026-10-25, and its telescope run on the TeSeek HM-17, 2026-10-25. Install it from the release asset and check its sha256, as `/conformu` does. Reports made with 4.5.3, 4.5.2 (build 56139), 4.5.2-rc.1 (build 56111) and 4.5.1 stay valid.
  - **Kernel 6.12.75-v8-16+ or higher.**: Note: kernel 6.12.75-v8-16+ is required to ensure ZWO EAF/EFW hardware compatibility. Without it, devices besides ZWO may or may not be recognized. Please check the kernel version.

- **Wi-Fi / Mount Notes**:
  - **Debian 13 (Trixie)**: Wi-Fi has been tested from Raspberry Pi to the mount. Due to the limited Wi-Fi power management on the Raspberry Pi, it is highly recommended to disable low power mode if you opt to connect via Wi-Fi to the mount. A USB connection to the mount is recommended when possible, as commands are much quicker and more reliable.

## Camera Drivers

The Remote Alpaca vendor (`remotealpaca`, issue #1753) serves the Camera device of another Alpaca server through this one. `CameraState`, `ImageReady`, the temperatures and `CoolerPower` are the values of the last poll of the other server; `StartExposure` reads `CameraState` Exposing at once, and the image is downloaded from the other server as ImageBytes when a client reads `ImageArray` (an other server that serves `ImageArray` only as JSON is not supported). `AbortExposure` and `StopExposure` are sent even while the polls fail. ConformU 4.6.0-rc.1 passes it with no errors, warnings or issues against the ASCOM Alpaca Simulators 0.4.0 through this server on the Raspberry Pi 5 rig on the 7.0 code (`stable/7.0` 044689d86, 2026-12-15, `AlpacaCore/conformu/Remote Alpaca/OmniSim/OmniSim-camera-Linux-arm64.txt`); a run on 2026-11-30 was also clean; a simulator is not hardware, so it has no row here yet.

### Altair

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| ALTAIR178M3 (mono, IMX178) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/Altair/ALTAIR178M3/) |
| ALTAIR662M2 (mono, IMX662) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/Altair/ALTAIR662M2/) |

<details>
<summary><strong>Altair Camera Driver Notes</strong></summary>

- **SDK**: Altair altaircamsdk 60.31589.20260531 (`libaltaircam.so`, shipped in the `.deb` with its udev rule `99-altaircam.rules`), MIT licensed (`license.txt` in the SDK tree). Altair Astro cameras are ToupTek OEM hardware, and the driver is the ToupTek camera driver running over Altair's own SDK, so readout modes, Offset (black level), binning and cooling behave as in the ToupTek notes below.
- **Connection**: USB. Select vendor **Altair** in the web UI, not ToupTek: the ToupTek SDK does not list Altair cameras (USB vendor id `16d0`), and each camera should be configured under one vendor only.
- **Validated models**: the table above is the list; every validated row links to its own ConformU report, which carries the ConformU version and pass counts for that model.
- **Tested model**: ALTAIR178M3 (uncooled mono, IMX178, 3040x2048, 2.4 micron pixels, firmware 3.5.0.20230826, ST4 guide port) on an OrangePi 3 LTS (Allwinner H6, Armbian trixie), ConformU 4.5.1 run on the board against AlpacaBridge over localhost, 2026-10-05.
- **Tested model**: ALTAIR662M2 (uncooled mono, IMX662, 1920x1080, 2.9 micron pixels, ST4 guide port) on an arm64 dev VM with a ToupTek GPCMOS01200KPF attached at the same time, ConformU 4.5.1 over localhost, 2026-10-14: each camera enumerated under its own vendor only, and the ToupTek camera passed the same run under the ToupTek vendor (report replaced by the 4.6.0-rc.1 run).
- **StopExposure**: not supported (`CanStopExposure = false`); use `AbortExposure`. The SDK gives no frame when an exposure is stopped early (#4188).
- **6.0 validation (#2134)**: ALTAIR662M2 on a USB 2 port of the ToupTek StellaVita (Raspberry Pi CM4, Debian 13 trixie arm64), the `v6.0.0-beta.8` release `.deb` (`8bfe5b2a4`), SDK 60.31589.20260531, 2026-12-05. ConformU 4.6.0-rc.1 (build 56430), run on the board against localhost: 0 errors / 0 issues / 0 timing; this is the linked report. The `.deb`'s `/usr/lib/udev/rules.d/99-altaircam.rules`, the only copy on the board, set the camera node to 0666 (`udevadm test`: `99-altaircam.rules:12 MODE 0666`), and the service user `alpacabridge` opened the camera. Rig checks shared with ToupTek: `CoolerOn` get, `CoolerOn` set (true and false) and `CoolerPower` raise PropertyNotImplemented (0x400) (#1914); twenty StartExposure (1 s) + AbortExposure pairs, sent together or 5 to 20 ms apart, all ended idle with no image and no `Altaircam_Trigger` (gdb probe), with "Exposure aborted before the frame started" logged for each (#1996); and seven back-to-back 0.5 s frames with an idle AbortExposure after the fifth ran on one `Altaircam_StartPullModeWithCallback` with no `Altaircam_Stop` (#1396).
- **7.0 validation (#3460)**: ALTAIR662M2 on ZWO AirPlus RK3568 (Debian 13 trixie arm64), SDK 60.31589.20260531, firmware 1.0.1.20260225, 2026-12-13, the #3643 fix build on `stable/7.0` (`94e43b744` plus the Player One wheel changes; the ToupTek camera driver Altair uses is as at `94e43b744`). ConformU 4.6.0-rc.1 (build 56430), run on the board against localhost: 0 errors / 0 issues / 0 timing; this is the linked report. Rig checks: `HeatSinkTemperature` is PropertyNotImplemented (0x400), and so are `CoolerOn` and `CoolerPower` ("Cooler not supported") on this uncooled camera; the web UI firmware row reads "1.0.1.20260225 (hardware 1.0.1.20250604, FPGA 1.3, production date 2026-02-27)" and its SDK row "60.31589.20260531"; 1 and 2 s exposures were ready 1.21 and 2.30 s after the start with distinct frames. A cable pull at rest and one 40 s into a 60 s exposure were each a lost link from the SDK's disconnect event (3 ms after the kernel logged the first, and 2 ms before it logged the second): one WARN, `Connected` false, members and the exposure in flight `NotConnected` "Altair camera disconnected (SDK event)", `DeviceState` empty; a Disconnect cleared the reason and Connect after the replug relinked in 1.1 s.
- **USB 2 port on the OrangePi 3 LTS**: on that board's USB 3 port the camera loses full frames with no error (the exposure never completes), at every speed level and through the vendor SDK alone; on its USB 2 port it delivered every frame, 0.81 s per full 16-bit frame. The ConformU run above used the USB 2 port. If exposures time out on another SBC, try a USB 2 port before suspecting the driver.

</details>

### GPhoto

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| Nikon D5300 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/GPhoto/Nikon%20D5300/) |
| Nikon D3200 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/GPhoto/Nikon%20D3200/) |
| Nikon D3300 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/GPhoto/Nikon%20D3300/) |
| Canon EOS 4000D | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/GPhoto/Canon%20EOS%204000D/) |
| Canon EOS 70D | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/GPhoto/Canon%20EOS%2070D/) |
| Canon EOS 250D | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/GPhoto/Canon%20EOS%20250D/) |
| Canon EOS 600D | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/GPhoto/Canon%20EOS%20600D/) |

<details>
<summary><strong>GPhoto Camera Driver Notes</strong></summary>

- **SDK**: libgphoto2 2.5.34, built from the vendored upstream tarball into a private prefix (`/usr/lib/alpacabridge/libgphoto2`) and shipped in the `.deb`, so the host's own libgphoto2 is neither linked nor changed; libraw from the distro (pkg-config). The only camera vendor here built on open-source libraries rather than a proprietary `.so`/`.a`.
- **Connection**: USB (PTP). Cameras enumerate by USB autodetect index (`cameraIndex`), same convention as ZWO/QHY/SVBONY/PlayerOne/ToupTek.
- **Coverage**: any Canon/Nikon/Sony body libgphoto2 recognizes over PTP should work, since the driver talks the generic PTP capture/config protocol rather than a per-model SDK. The bundled library holds only the PTP camera driver, so a camera that does not use PTP is not detected: for example Pentax DSLRs that use the Pentax protocol (such as the K-1, K-3 III and K-70), the Canon EOS D30 and D60, early Canon PowerShot and Nikon CoolPix models, and a Canon EOS 10D, 20D, 300D, 350D or 5D whose USB menu is not set to PTP (in PTP mode libgphoto2 lists no remote capture for these five). Sensor geometry (CameraXSize/CameraYSize/BayerOffsetX/Y/MaxADU) is learned from a real decoded RAW frame the first time a given model connects on a rig, then cached — see `.github/instructions/gphoto.instructions.md`. Confirmed generalizing across models on the same rig: the D3200's real RAW crop (6034x4012) and 12-bit ADC (MaxADU 4095) were both learned automatically and differ from the D5300's (6016x4016, MaxADU 16383) with no code or config change, just swapping the physical camera; the D3300 then primed as the D5300's crop (6016x4016) with the D3200's 12-bit MaxADU (4095), a third combination learned the same way. `PixelSizeX`/`PixelSizeY` come from a static per-model table (~140 interchangeable-lens Nikon/Canon bodies); any other model, including every fixed-lens PTP compact/camcorder libgphoto2 also supports, reports 0 (ASCOM "unknown").
- **ISO modeled as Gain Index, not Gain Value**: unlike every other camera driver here, ISO is a discrete `Gains()` list (the camera's actual ISO choices) rather than a continuous register, since that is what a DSLR's hardware actually offers. `GainMin`/`GainMax` correctly throw `PropertyNotImplemented`.
- **Tested models**: Canon EOS 4000D (first Canon body; reported by a user on a Raspberry Pi 5, Debian 13, libgphoto2 2.5.31, AlpacaBridge 4.0.0, issue #611: 5202x3464, MaxADU 16383, 4.3 micron pixels), Canon EOS 70D (its own Raspberry Pi 5, Debian 13, libgphoto2 2.5.31, AlpacaBridge 4.0.0 built from main `2f0c8338`, issue #637: 5496x3670, MaxADU 15303, 4.1 micron pixels) and Canon EOS 250D (sold as the EOS 200D II in Asia; the same Raspberry Pi 5 and build: 6024x4020, MaxADU 16383, 3.72 micron pixels). Canon bodies have no standalone `bulb` widget, so the driver holds the shutter open with an `eosremoterelease` press/release pair (`Press Full MF` / `Release` on the bundled libgphoto2 2.5.34, `Press Full` / `Release Full` on 2.5.31) plus the shutter-speed `bulb` choice (issue #640): `ExposureMax` is 3600 s on the 70D and 250D when a whole pair is present. The 250D (mode dial M, shutter Bulb) is rig-verified: 60 s, 300 s and abort work on libgphoto2 2.5.31 (2026-10-09), and on the bundled 2.5.34 (nightly `g733e0bf`, 2026-10-16) a 60 s frame works and ConformU 4.5.1 on Linux arm64 reports 0 errors, 0 issues. The 70D is rig-verified for bulb on mode dial B: 60 s, 300 s and abort work on 2.5.31 (2026-10-09), and on the bundled 2.5.34 (nightly `g733e0bf`, 2026-10-16) a 60 s frame works and ConformU 4.5.1 on Linux arm64 reports 0 errors, 0 issues; on B the shutter-speed list holds only `bulb`, every exposure takes the bulb path, and the driver does not write the shutter-speed widget. On mode dial M the 70D's shutter-speed list has no `bulb` choice (it stops at 30 s), so `ExposureMax` is 30 s there; ConformU 4.5.1 on 2.5.34 also passes with 0 errors, 0 issues on M (native speeds only, nightly `g914e29f`, 2026-10-16; the Canon remote-release fix does not touch that path, since it applies only when a `bulb` choice exists). The EOS 4000D is user-verified on its Raspberry Pi 5 (Debian 13, libgphoto2 2.5.31, issue #1063): on a 5.0.0 nightly built from main (`d650b5f`) `ExposureMax` is 3600 s, ConformU 4.5.1 on Linux arm64 (2026-10-12) reports 0 errors, 0 issues, and a 60 s frame through NINA completed. The user also reports a 60 s exposure stopped after 10 s as working, but NINA's log shows no download for it, so that result is not confirmed; the camera-side settings are not recorded either (both asked on #1063). On 4.2.0, without the bulb path, the same body reads `ExposureMax` 30 and NINA's 60 s exposure is refused with `InvalidValue`. The Canon EOS 600D is user-verified on a Raspberry Pi 5 (Debian 13, libgphoto2 2.5.31, AlpacaBridge 4.2.0, mode dial M, body cap on, issue #1077): ConformU 4.5.2-rc.1 (build 56111) on Linux arm64 (2026-10-17) reports 0 errors, 0 issues and no timing violations, with 5202x3464, MaxADU 13584, 4.3 micron pixels and `ExposureMax` 30 s, since 4.2.0 has no bulb path. The user also reports that a 5.1.0 nightly (`gb7a0b18`) reads `ExposureMax` 3600 s and that NINA ran a 40 s frame and a 40 s frame stopped after 10 s (no download, as expected); no log of those runs is attached, so the bulb result is not confirmed. Other Canon bodies need their own check. Decoding the 70D's 20 MP CR2 takes about 4 s on a Raspberry Pi 3 (about 8 s per frame end to end, against about 4 s on a Pi 5), which makes ConformU's `StartExposure` wait time out there, so do not validate DSLRs on a Pi 3 (only the Pi 3 and Pi 5 were run on this body). The 250D needs the lens on MF: with AF the geometry priming capture and every exposure fail with `gp_camera_capture failed: Unspecified error` and no frame arrives. Nikon D5300, Nikon D3200 and Nikon D3300 were run on Linux arm64 (USB), same rig, same AlpacaBridge device slot -- swapped without reconfiguration. The D3300 primed as 6016x4016, MaxADU 4095, 3.92 micron pixels (libgphoto2 2.5.31, AlpacaBridge 4.0.0). Bulb exposures (anything past the body's 30 s native ceiling) validated on the D3300: 60 s and 300 s frames through the Alpaca API on the OpenAstro ASIAIR Pro image (issue #569). Camera-side settings for bulb: mode dial M, shutter speed Bulb, lens on MF, Long exposure NR Off.
- **ConformU**: 0 errors, 0 issues, 0 timing issues on every model in the table above: 4.5.1 (4.5.2-rc.1 for the Canon EOS 600D), and 4.6.0-rc.1 for the current Canon EOS 70D and 250D reports. The Canon EOS 70D reports, mode dial M (`Linux-arm64-usb.txt`) and mode dial B (`Linux-arm64-usb-bulb.txt`), are ConformU 4.6.0-rc.1 runs on a test build of `stable/7.0` with the StopExposure and cable-pull changes (#4174, #4175; bundled libgphoto2 2.5.34, Raspberry Pi 5, 2026-12-28): 0 errors, 0 issues, no timing misses. On that build, StopExposure 5 s into a 35 s bulb gave a frame with `LastExposureDuration` 4.96 s, and on M a 20 s exposure ran to its end after StopExposure. The Canon EOS 250D (mode dial M) report was re-run with ConformU 4.6.0-rc.1 on AlpacaBridge 6.0.0-beta.8 (tag `v6.0.0-beta.8`, `8bfe5b2a4`, bundled libgphoto2 2.5.34, Raspberry Pi 5, 2026-12-05): 0 errors, 0 issues, no timing misses. On 6.0.0-beta.8 the 70D on B read 2.091 s, one ConformU issue, because the bulb timer counted the remote-release press latency (#3201). Bulb past 30 s on stable/6.0 `44fa1767f` (2026-12-05): the 70D on B took 35 s (`LastExposureDuration` 35.078) and, with mirror lock-up on, 5 s and 35 s, each 2.0 s longer end to end (the mirror lock-up settle) and none near a 60 s stall. The 250D took 60 s (`LastExposureDuration` 60.149). A 70D switched off between frames failed the next `StartExposure` in the worker, and the client's next read answered `NotConnected`.

</details>

### iOptron

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| iCAM178M | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/iOptron/iCAM178M/) |
| iCAM462C | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/iOptron/iCAM462C/) |
| iCAM464C | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/iOptron/iCAM464C/) |
| iGuider (guide camera) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/iOptron/iGuider/) |

<details>
<summary><strong>iOptron Camera Driver Notes</strong></summary>

- **Backend**: the iCAM cameras are rebadged Player One cameras (iCAM178M = USB `a0a0:178b`, iCAM462C = `a0a0:462a`, iCAM464C = `a0a0:464a`; the Player One SDK enumerates them by their iCAM names). It is served by the Player One camera driver (Player One Camera SDK v3.11.0) and needs the `ALPACACORE_ENABLE_PLAYERONE` build flag; iOptron publishes no camera SDK.
- **Configuration**: select vendor iOptron, device type Camera, and the camera serial number or index. iCAM shares the Player One camera list and serial binding rules below.
- **Behavior**: identical to the Player One camera driver (see Player One Driver Notes below), including dew heater and fan Actions on cooled models.
- **Validated**: ConformU 4.5.0 on iCAM178M (mono), iCAM462C (color, RGGB) and iCAM464C (color) hardware (Raspberry Pi, Linux arm64, 2026-08-26): 0 errors, 0 issues, all members within timing targets on all three.
- **USB link health matters**: a marginal cable/port shows up as `libusb: error [op_set_configuration] failed, error -1 errno 71` in the server log, and the camera then answers with a -300 CCDTemperature, fails PulseGuide (`POASetConfig(bool): operation failed`) and never delivers a frame before dropping off the bus. Re-seat the camera on a direct USB 3 port with a known-good cable; the driver is not at fault. Cold ConformU processes on the Pi show ~0.1-0.16 s first-use marks on enum-typed members (CameraState, SensorType); these are ConformU-side JIT, not the driver, and a warm re-run in the same session is clean.
- **iGuider guide camera**: a separate driver, chosen as vendor **iOptron iGuider** (not iOptron) in the web UI. The iGuider 1 (USB `0130:1466`, 1280x960 mono, 3.75 um) is a UVC camera driven over Linux V4L2 with no vendor SDK; the service user needs the `video` group, which the `.deb` grants. Exposures run 0.01 to 3.5 s in the camera's 12 fixed steps (StartExposure rounds to the nearest; LastExposureDuration reports the step), Gain 0 to 13, software subframes, no binning or cooling, and no ST-4 port, so guide pulses go to the mount. The camera streams from connect to disconnect, so the first exposure after an exposure change waits out up to three frames at the old setting (from 3.5 s down to 0.01 s, about 10 s once). An optional device path (`/dev/v4l/by-id/...` survives a replug) pins one camera; blank finds the first iGuider.
- **iGuider validated**: ConformU 4.5.2 on an iGuider 1 (`bcdDevice` 1.00) on a Raspberry Pi CM4 rig (Debian 13 arm64, kernel uvcvideo, camera behind a USB 2.0 hub), 2026-10-21: 0 errors, 0 issues, all members within timing targets (slowest DeviceState, 0.021 s). A VMware arm64 VM could not stream it (its virtual EHCI controller drops the isochronous video), so test on real USB.
- **Verified OS/Architecture**: Linux arm64 (Raspberry Pi).

</details>

### Player One

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| Ceres 462M | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/Player%20One/Ceres%20462M/) |
| Uranus-C PRO | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/Player%20One/Uranus-C%20PRO/) |
| Mars-C II | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/Player%20One/Mars-C%20II/) |

<details>
<summary><strong>Player One Driver Notes</strong></summary>

- **Camera selection** (#4329, fake SDK tests): Player One and iOptron iCAM cameras use a saved serial number even if the USB order changes. An absent serial-bound camera fails to connect. An index-only entry learns the serial and model on its first successful connection. Check the index before that connection. A camera without a serial keeps using its index. Change the index in the web form to clear a saved serial.
- **SDK**: Player One Camera SDK v3.11.0 (build target)
- **Connection**: USB (requires udev rules `99-player_one_astronomy.rules`)
- **Tested models**: Ceres 462M (uncooled), Mars-C II (uncooled guide camera, IMX290), and Uranus-C PRO (cooled, IMX585) on Linux arm64.
- **Uranus-C PRO ConformU** 4.6.0-rc.1 (build 56430) — 0 errors / 0 issues / 0 timing, AlpacaBridge 6.0.0-beta.6 on the ASIAIR Pro (Raspberry Pi 4, Debian 13 trixie arm64, localhost, USB 3), 2026-11-28; this is the linked report. On that rig a bare USB pull left `Connected` true (Player One has no decision 0009 loss state yet, #2717), and `CCDTemperature` read `-300.0` with no error until the camera was reopened; one Disconnect and Connect from every client recovered it after the replug.
- **6.0 rig check (#2138)**: Uranus-C PRO on the ToupTek StellaVita, the `v6.0.0-beta.8` release `.deb`, SDK 3.10.1, 2026-12-05. A second `StartExposure` during a 3 s exposure is refused with `InvalidOperation` and the first frame still arrives (#1024). `AbortExposure` during the exposure returns to Idle with `ImageReady` false and no error, 3 of 3; during the download it is refused with `InvalidOperation` and the frame completes, 5 of 5, so no failed download is ever reported (#1745). After a Disconnect and Connect that reopened the camera, the cooler came back on at its -5 C setpoint and kept cooling, 18.7 to 13.6 C in 40 s (#1998). Full frames at bin 1 and bin 2 showed no horizontal stripes: row-to-row steps match column-to-column ones. The driver exposes only the Normal readout mode and software-selected binning, so the HDR mode with hardware bin 2 that SDK 3.10.1 fixed (#1129) is not reachable through it.
- **7.0 rig check (#3461, #3639)**: Ceres 462M and Uranus-C PRO on the ZWO AirPlus RK3568 (Debian 13 arm64), SDK 3.11.0, 2026-12-13. Ceres: 20 `StartExposure` and `AbortExposure` pairs sent together all ended Idle with no frame served, so an abort during the start is never lost; `ReadoutMode` 1, 2 and -1 answer `InvalidValue`, connected or not; `attachedcameras` lists both cameras with their serials. A bare cable pull was found through the -300 temperature read within 2 s idle and within 3 s during a 300 s exposure (`Connected` false, members `NotConnected` with the reason, `DeviceState` empty, one WARN), and a Connect after the replug reopened the camera. On the 7.0 build a camera whose next call came after a re-enumeration (the `attachedcameras` list, another device's Connect) stayed `Connected` and answered `InvalidValue` (#3639). With the fix it is lost at that call, a Disconnect during an exposure after a pull and a re-enumeration completes, and a Connect after the replug relinks in 181 ms and takes a frame ([Player One notes](.github/instructions/playerone.instructions.md)).
- **Cooling (TEC)**: Capability-gated on the SDK's `POA_COOLER` / `POA_TARGET_TEMP` config attributes. Uncooled cameras report `CanSetCCDTemperature = false` and `CanGetCoolerPower = false`, and `CoolerOn` / `CoolerPower` raise `PropertyNotImplemented`. Cooler control (`CoolerOn`, `SetCCDTemperature`, `CoolerPower`) validated on Uranus-C PRO hardware: reaches and holds the target temperature with closed-loop power regulation.
- **Dew Heater / Fan**: Cooled models expose the lens heater and radiator fan two ways — camera custom Actions (`GetHeaterPower`/`SetHeaterPower`/`GetFanPower`/`SetFanPower`, percent) and the **Player One Thermal Switch** device (see Switch Drivers below) for slider control in clients like NINA. Both are runtime-only by design; no setting persists across connects. Note the fan does not auto-vary with temperature — `CoolerOn` turns cooler + fan on and the fan runs at its set power.
- **Pulse guiding**: Capability-gated on `isHasST4Port`. Driver times the pulse duration via `POA_GUIDE_NORTH/SOUTH/EAST/WEST` bool toggles.
- **StopExposure**: not supported (`CanStopExposure = false`); use `AbortExposure`. `POAStopExposure` discards the frame on the camera (checked on the Ceres 462M, issue #1023), so there is no partial image to return. Ceres 462M re-validated with ConformU 4.5.1 on 2026-10-15 with this change: 0 errors, 0 issues, all members within timing targets.
- **Ceres 462M ConformU** 4.6.0-rc.1 (build 56430) — 0 errors / 0 issues / 0 timing, AlpacaBridge 7.0.0~beta2 with the #3639 fix on the ZWO AirPlus RK3568 (Debian 13 trixie arm64, localhost, USB 3), 2026-12-13; this is the linked report, and it replaces the 2026-10-15 ConformU 4.5.1 run. The 7.0 release candidate build (4ad851afc) passed the same run the same day.

</details>

### QHY

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| QHY268C | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/QHY/QHY268C/) |
| miniCam8M | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/QHY/miniCam8M/) |
| QHY5III585M | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/QHY/QHY5III585M/) |

<details>
<summary><strong>QHY Driver Notes</strong></summary>

- **SDK**: QHY CCD SDK 26.07.28.10 (build target)
- **Connection**: USB (requires udev rules and firmware; see below)
- **Cooler power**: `CanGetCoolerPower` returns false; cooler power reporting is not implemented to avoid SDK timeouts.
- **PulseGuide**: runs the SDK guide call in the driver's pulse slot (joined by the destructor) so the initiator returns immediately (ControlQHYCCDGuide blocks for the full pulse duration on real hardware).
- **Cooler/temp SDK calls**: `ControlQHYCCDTemp` and `SetQHYCCDParam` have no SDK-side timeout and can occasionally run well past their typical duration on real hardware. Disconnect waits at most 2 s for the background work that makes these calls, then goes on and leaves that work cancelled (never detached); removing the camera or stopping the server waits until a stuck call returns. The QHY SDK handle is reference-counted, so the close never invalidates a handle that a call in flight still uses.
- **Fixed — Readout mode "Linearity HDR" (index 1) used to take ~60-75s per frame regardless of exposure duration; now completes in under a second, same as "Full Resolution".** Root cause (found 2026-08-12, confirmed A/B/A across three back-to-back runs on real miniCam8M hardware): `SetQHYCCDReadMode()` must be called **before** `InitQHYCCD()` for the slow-mode download to run at full speed — QHY's own official `VS2022_Basic_Single` Windows sample does exactly this (`SetQHYCCDReadMode` is the very first call after `OpenQHYCCD`, ahead of `SetQHYCCDStreamMode`/`InitQHYCCD`), but every client examined during the investigation (this driver, standalone repros, and INDIGO's independent `ccd_qhy`/`ccd_qhy2` driver on both its current and historical 2.0.0.23 release) calls `SetQHYCCDReadMode` well after the handle's initial `InitQHYCCD`, since the read mode is a client-driven property set after connect, not a fixed startup choice. The fix does not require closing/reopening the handle (which is unsafe here — it's shared with the CFW driver via ref-counting): `QHYSDKWrapper::set_readout_mode()` simply re-invokes `InitQHYCCD()` on the same already-open handle immediately after `SetQHYCCDReadMode()`, which reproduces the fast path exactly. Before landing on this, the investigation ruled out SDK version (3 builds), `CONTROL_USBTRAFFIC`/`CONTROL_SPEED`, a background warm-up capture, and `GetQHYCCDEffectiveArea` — none of those made any difference, confirming the pacing was never actually about the download itself, only about the ordering of the mode switch relative to `InitQHYCCD`.
- **Known SDK/firmware limitation — Gain and Offset cannot be changed while readout mode "Linearity HDR" (index 1) is active.** `SetQHYCCDParam(CONTROL_GAIN/OFFSET, ...)` returns success but the value silently never changes (confirmed stuck at fixed values, e.g. Gain 9 / Offset 100, regardless of what's requested) while in this mode — likely because HDR combines multiple internal capture stages that need fixed gain/offset, and the SDK doesn't surface that as an error. This is pre-existing behavior, not caused by the `InitQHYCCD` re-run above: confirmed identically with the driver's original single-`InitQHYCCD` call order (no re-init involved) and with a full `CloseQHYCCD`+`OpenQHYCCD` cycle, so no available driver-side workaround changes it. `set_readout_mode()` re-pushes the client's last-set Gain/Offset after every mode switch on a best-effort basis (correctly restores them when switching between modes that DO honor the write; harmlessly no-ops while landing in/staying in HDR mode, matching the SDK's own silent-ignore behavior).
- **Filter wheel calls block for up to ~64s during a concurrent camera exposure/download (intentional trade-off).** `move_cfw()`/`get_cfw_position()` share the same per-handle `call_mutex` that a camera download holds for its whole duration on the miniCam8M's integrated CFW (they're the same physical USB handle). Un-serializing them would restore fast CFW polling during an exposure, but would also reopen the exact hang the shared mutex exists to prevent — a concurrent CFW call on a wedged handle hanging forever instead of queuing behind a bounded (if slow) download. A physically desirable filter move never happens mid-exposure anyway; a `Position` poll during a long download stalling instead of returning instantly is the accepted cost. The same `call_mutex` hold also covers `set_readout_mode()`'s re-`InitQHYCCD()` (complete mode writes measured about 1.9s on the miniCam8M/SDK 26.07.28.10 issue #1634 rig run), so a live CFW call issued during a readout-mode switch queues behind it too; this overlap was not separately reproduced against a physical CFW move in flight. The camera's cached getters no longer share that wait (issue #1634).
- **Reconnecting refuses to proceed while a prior exposure worker might still be wedged, rather than risking a second physical handle.** If a download's `join_exposure_thread()` timed out (2s) and detached rather than joined, the worker can still be alive inside `GetQHYCCDSingleFrame` when a client later disconnects and reconnects. `disconnect()`'s `close_camera()` call erases the SDK wrapper's handle-map entry regardless, and `open_camera()` only reuses a handle while that entry survives — so a bare reconnect would otherwise `OpenQHYCCD()` a second, independent handle to the same physical USB device while the zombie's own handle might still be in flight. `connect()` now checks `exposure_thread_running_` first and throws a clear "still finishing" error instead; the client can retry once the zombie's blocking call eventually returns (or the process needs a restart, same ceiling as every other reap path in this driver).
- **Exposure watchdog's buffer-size-derived deadline extension only applies to readout modes other than index 0.** Index 0 ("Full Resolution") is the SDK's fast/default mode on every QHY camera examined so far and its transfers complete in a few seconds; extending its watchdog deadline using the same buffer-size floor as HDR-style modes would only delay detecting a genuine hang on it (e.g. a 36MB buffer would otherwise compute an ~87s floor, versus the flat 60s margin that already covers that mode).
- **Tested model**: miniCam8M monochrome on OPi6 (Armbian trixie arm64), QHY CCD SDK 26.07.28.10, issue #1634 candidate incorporating upstream `956c5d5c`, camera source SHA-256 `6102cdafb3b8dd0f9dc996255cceb77badf5547e531178cbc39970896abd0fd5`, 2026-10-26 UTC. The hardware candidate was a QHY-only build; all 3,565 all-vendor Core/HTTP software tests passed separately. The QHY-only executable stayed byte-identical after the latest upstream SDK merge.
- **Control-cache and cooler-OFF validation (#1673, #1726)**: miniCam8M on OPi6, SDK 26.07.28.10, all-vendors server based on upstream `abd42bbf`, 2026-10-27 UTC. Camera source SHA-256 `d8788329853011aaea51d88e881da9567bd96b7a0b190df98a79dfc052dfe689`; wrapper source SHA-256 `81fff9cd0e73c1f0e443598a79823569500eb16bda1082e972b69360ed855bd9`. All eight cached getters took 0.9–2.1 ms while `GetQHYCCDSingleFrame` was in flight during an 8 s full-frame HDR exposure; the complete capture took 9.11 s, so the historical 64 s download was not reproduced. HDR ignored Gain/Offset writes to zero and read back 9/100; switching to normal mode restored the requested 0/0. Plain disconnect preserved requested cooling; an OFF followed by disconnect received one successful SDK PWM-zero acknowledgement. Physical PWM was not measured independently. The ConformU 4.5.3 report of that run ([in git history](https://github.com/open-astro/AlpacaBridge/blob/2a1ded2eb497f3d2d827f169898cccf07c6e9ad7/AlpacaCore/conformu/QHY/miniCam8M/Linux-arm64.txt), replaced by the 6.0 refresh) has 0 errors, issues, warnings or timing violations. Fake SDK tests separately cover accepted OFF during disconnect, retained-handle ordering and late PID completion.
- **Tested model**: QHY5III585M (monochrome, uncooled) on the ZWO ASIAIR Plus (RK3568, OpenAstro mainline image), QHY CCD SDK 26.07.28.10, 2026-12-12 (7.0 test plan #3457). The build was `stable/7.0` at `8eecaee06` with the #3591 fix. Real USB cable pulls: an idle pull found by the next PulseGuide (`IsPulseGuiding` raised the reason), Gain write and StartExposure (`NotConnected` "is no longer listed by the SDK", `Connected` false, `DeviceState` empty); a pull during a 20 s exposure found 290 ms after the kernel dropped the camera (the frame read failed 37 ms after the removal while the SDK still listed it, and the 250 ms re-check found it gone); after each replug one Connect relinked in about 2.3 s and a frame downloaded. AbortExposure (0.10 s) and Disconnect (1.2 s) during a 30 s exposure, and StartExposure right after an AbortExposure, passed on the build before the fix.
- **Cooler follow-up validation (#1735)**: miniCam8M on OPi6 (Armbian trixie arm64), SDK 26.07.28.10, all-vendors candidate based on upstream `6aee89d0`, 2026-10-27 UTC. Camera source SHA-256 `b7eaca97035157bb459c0a3a0bf8b370b0d3ad1cf4a2404a2f8f758a9c7c316e`. Both readout modes, control getters, a 64×64 binned dark exposure, cooler ON/OFF cycles, and disconnect/reconnect passed. That run's ConformU 4.5.3 report ([in git history](https://github.com/open-astro/AlpacaBridge/blob/e25d7c65cbb48d23d38088561755505ba7ce8eb4/AlpacaCore/conformu/QHY/miniCam8M/Linux-arm64.txt), replaced by the 6.0 refresh) records no errors, warnings, issues, or timing violations, using an isolated localhost server on port 16835 with ST-4 unplugged. Final cleanup received a fresh successful SDK PWM-zero acknowledgment, verified CoolerOn=false, and disconnected before stopping the test server; CCD temperature was 17.1°C. Physical PWM/current was not independently measured, and integrated-wheel hardware conformance was not re-run.
- **ConformU**: 4.6.0-rc.1 (build 56430) ([miniCam8M report](AlpacaCore/conformu/QHY/miniCam8M/Linux-arm64.txt), 2026-11-28, the `v6.0.0-beta.6` release `.deb`, `stable/6.0` at `c40c1b4b9`, on the OPi6 over localhost) / 4.6.0-rc.1 (build 56430) ([QHY5III585M report](AlpacaCore/conformu/QHY/QHY5III585M/Linux-arm64.txt), 2026-12-12, the #3591 build on the ASIAIR Plus over localhost) — 0 errors, 0 issues, 0 warnings and 0 timing violations on both.
- **6.0 rig check (#2135)**: miniCam8M monochrome on OPi6 (Armbian trixie arm64), SDK 26.07.28.10, the `v6.0.0-beta.6` release `.deb`, 2026-11-28. A 2x2 bin survived ReadoutMode 0 to 1 to 0 with NumX/NumY at the binned full sensor (#1678); ImageArray kept a completed 1928x1090 frame after a geometry change to 1x1 1000x800, and the next frame was 1000x800 (#966). A USB pull during a 60 s exposure made `GetQHYCCDSingleFrame` return the generic `QHYCCD_ERROR` (-1), not `QHYCCD_ERROR_DEVICELOSE`: the body kept the failure (`ImageReady` raised "The camera failed to deliver the frame", CameraState Idle) and `Connected` stayed true; AbortExposure and Disconnect answered at once, and after the replug one Connect recovered the camera and a full frame downloaded. The #1709 watchdog path did not fire, since the frame call returned at the pull.
- **USB recovery evidence (#1211)**: the [supplemental miniCam8M report](AlpacaCore/conformu/QHY/miniCam8M/Linux-arm64-usb-recovery.txt) passed after shared camera/wheel power-loss recovery on the stable-based all-vendors candidate with SDK 26.06.04.16. It does not validate the rebased build or main's SDK 26.07.28.10; see [build provenance and limits](docs/qhy-usb-recovery.md#final-all-vendors-recovery-and-conformance-result).

</details>

### SVBONY

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| SV905C2 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/SVBONY/SV905C2/) |
| SC715C | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/SVBONY/SC715C/) |
| SC571CC | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/SVBONY/SC571CC/) |

<details>
<summary><strong>SVBONY Driver Notes</strong></summary>

- **Camera selection**. The first successful connection by index saves the serial number and model if the SDK lists a serial number. After that, the device follows the serial number across USB order changes. A missing or ambiguous serial stops the connection. Change the index in the web form to select another camera. A camera that reports no serial stays on its index. Tests used simulated cameras only.
- **SDK**: SVBONY Camera SDK v1.13.5 (build target) 
- **Connection**: USB (requires udev rules `90-ckusb.rules`)
- **SV242 focuser: not yet tested on hardware**. The driver is in the build but not in the table above: it has run only against a simulated focuser. Reports from a real SV242 are welcome
- **SC715C backend**: the SC715C is a rebadged **ToupTek G3M715C** (same sensor/hardware) and is NOT recognized by the SVBONY SDK. It is served by the ToupTek camera driver (ToupTek toupcamsdk) and needs the `ALPACACORE_ENABLE_TOUPTEK` build flag — select vendor **ToupTek**, not SVBONY, in the web UI; the ToupTek SDK enumerates it under its native name `G3M715C`. Same rebadge pattern as the iOptron iCAM cameras above (rebadged Player One hardware), except that the router aliases vendor `ioptron` + camera onto the Player One driver, so iCAM owners still select `ioptron`. SVBONY has its own driver and no such alias, which is why the SC715C must be configured as ToupTek.
- **SC715C validated**: ConformU 4.5.1 on Linux arm64, 2026-09-11: 0 errors, 0 issues, 0 timing issues. (Note: ConformU 4.5.0 on arm64 has a known timing-report bug unrelated to any driver — see General Notes above.)
- **SC571CC backend**: the SC571CC is a rebadged **ToupTek ATR2600C** (cooled color, IMX571 — the color counterpart of the ATR2600M below, same sensor/hardware) and is NOT recognized by the SVBONY SDK. It is served by the ToupTek camera driver and needs the `ALPACACORE_ENABLE_TOUPTEK` build flag — select vendor **ToupTek**, not SVBONY, in the web UI. Unlike the SC715C, the ToupTek SDK enumerates this one under its SVBONY badge name `SC571CC`, not as `ATR2600C`. Same rebadge pattern as the SC715C above.
- **SC571CC validated**: ConformU 4.5.1 on Linux arm64, 2026-09-13: 0 errors, 0 issues, 0 timing issues.

</details>

### ToupTek

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| GPCMOS01200KPF | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ToupTek/GPCMOS01200KPF/) |
| GPCMOS02000KPA | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ToupTek/GPCMOS02000KPA/) |
| ATR2600M (cooled, IMX571) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ToupTek/ATR2600M/) |
| ATR2600C (cooled color, IMX571, rebadged as SVBONY SC571CC) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/SVBONY/SC571CC/) |
| GPM662M (mono, IMX662) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ToupTek/GPM662M/) |
| ATR585M (cooled mono, IMX585) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ToupTek/ATR585M/) |
| G3M715C (IMX715, rebadged as SVBONY SC715C) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/SVBONY/SC715C/) |
| G3M678C (color, IMX678) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ToupTek/G3M678C/) |

<details>
<summary><strong>ToupTek Driver Notes</strong></summary>

- **SDK**: ToupTek toupcamsdk 2026-05-19 (build target)
- **Connection**: USB (self-contained `libtoupcam.so`; no libusb/libudev link dependency)
- **Tested models**: GPCMOS01200KPF and GPCMOS02000KPA (guide cameras), ATR2600M (cooled APS-C mono, IMX571), ATR2600C (cooled APS-C color, IMX571, sold rebadged as the SVBONY SC571CC), ATR585M (cooled mono, IMX585, HCG/LCG/HDR readout modes), GPM662M (uncooled mono, IMX662, HCG/LCG readout modes) and G3M678C (uncooled color, IMX678) — all ConformU-validated on Linux arm64. G3M715C (also sold rebadged as SVBONY SC715C — see the SVBONY section) is validated too. Other ToupTek models sharing the same SDK are expected to work but have not been individually verified.
- **ConformU**: 4.3.0 — ATR2600M: 0 errors, 0 issues, 0 timing issues (SDK 59.30701.20260128). 4.5.0 — GPM662M (Raspberry Pi, 2026-08-26): 0 errors, 0 issues, all members within timing targets. 4.5.1 — G3M715C (sold as the SVBONY SC715C, 2026-09-11): 0 errors, 0 issues, 0 timing issues; report under `AlpacaCore/conformu/SVBONY/SC715C/`. 4.5.1 — ATR2600C (sold as the SVBONY SC571CC, 2026-09-13): 0 errors, 0 issues, 0 timing issues; report under `AlpacaCore/conformu/SVBONY/SC571CC/`. 4.5.2 — G3M678C (a user's Raspberry Pi 5, Debian 13, AlpacaBridge 5.1.0 nightly `g7f037d8`, 2026-10-18, issue #1300): 0 errors, 0 issues, 0 timing issues. 4.5.3 — GPCMOS01200KPF and ATR2600M re-validated on SDK 60.31488.20260519 (ToupTek StellaVita, Raspberry Pi CM4, AlpacaBridge 5.0.0 at PR #1147 head `e0e314f2`, ConformU on the board against localhost, 2026-10-25): 0 errors, 0 issues, 0 timing issues; ATR2600M full-frame 6224 x 4168 ImageArray in 1.1 s (report replaced by the 4.6.0-rc.1 run). 4.6.0-rc.1 (build 56430) — GPCMOS01200KPF and ATR2600M re-validated at 6.0 on the same SDK and board (Debian 13 trixie arm64), the `v6.0.0-beta.8` release `.deb` (`8bfe5b2a4`; the ToupTek sources are unchanged at `stable/6.0` `e9d27fc77`), ConformU on the board against localhost, 2026-12-05 (issue #2130): 0 errors, 0 issues, 0 timing issues. GPCMOS01200KPF and ATR2600M re-validated at 7.0 with 4.6.0-rc.1 (build 56430) on the #3643 fix build on `stable/7.0` (`94e43b744` plus the Player One wheel changes; the ToupTek sources are as at `94e43b744`, which has #3637), ZWO AirPlus RK3568 (Debian 13 trixie arm64), ConformU on the board against localhost, SDK 60.31488.20260519, 2026-12-13 (issue #3459): 0 errors, 0 issues, 0 timing issues; these are the linked reports. **7.0 rig checks (#3459)**: on both cameras a cable pull at rest and one 19 s into a 60 s exposure are each a lost link within 11 ms of the kernel disconnect (ATR2600M 11 and 2 ms, GPCMOS01200KPF 4 and 1.5 ms), from the SDK's disconnect event (one WARN, `Connected` false, members and the exposure in flight `NotConnected` "ToupTek camera disconnected (SDK event)", `DeviceState` empty); a Disconnect clears the reason and Connect after the replug relinks in 0.5 to 0.7 s. `HeatSinkTemperature` is `PropertyNotImplemented`; the web UI firmware row reads "4.1.2.20221031 (hardware 4.0, FPGA 4.34, production date 2026-03-10)"; a set point outside the SDK's range is InvalidValue; three exposures of 1 to 3 s were each ready within 1 s after their duration, with distinct frames; the camera stays in `attachedcameras` during an exposure. The first `CCDTemperature` read after the camera powers up returns 0.0 (the SDK has no sensor reading yet); a reconnect without a power cycle reads the real value at once.
- **6.0 rig check (#2130)**: same board, build and SDK, 2026-12-05. On the uncooled GPCMOS01200KPF, `CoolerOn` get, `CoolerOn` set (true and false) and `CoolerPower` raise PropertyNotImplemented (0x400) (#1914). With a gdb probe on the SDK, seven 0.5 s exposures on each camera, with an idle AbortExposure after the fifth (PHD2's loop stop), ran on one `Toupcam_StartPullModeWithCallback` from the connect and one `Toupcam_Trigger(1)` per frame, with no `Toupcam_Stop` between frames (#1396). Twenty StartExposure (1 s) + AbortExposure pairs on the GPCMOS01200KPF, sent together or 5 to 20 ms apart, all ended idle with no image and no trigger; the server logged "Exposure aborted before the frame started" for each, and the next exposure completed (#1996).
- **Cooling (TEC)**: Capability-gated on `TOUPCAM_FLAG_TEC` / `TOUPCAM_FLAG_TEC_ONOFF`. Uncooled cameras report `CanSetCCDTemperature = false`. On cooled models (ATR2600M) `CoolerOn` / `SetCCDTemperature` / `CoolerPower` drive the TEC; verified reaching −10 °C on hardware.
- **Readout modes (conversion gain + High Full Well)**: on sensors that support them, ASCOM `ReadoutModes` exposes the conversion-gain (`HCG` / `LCG`, plus `HDR` on HDR-capable models) and `High Full Well` hardware modes as a dropdown (e.g. NINA). On the IMX571 these trade read-noise vs full-well (HCG = low noise; LCG / High Full Well = larger full well, ~51 ke⁻ → ~100 ke⁻). Sensors without these keep a single `Normal` mode.
- **Offset**: exposed as ASCOM `Offset` (black level, `TOUPCAM_OPTION_BLACKLEVEL`) on cameras reporting `TOUPCAM_FLAG_BLACKLEVEL`; `OffsetMax` scales with the output bit depth. Cameras without it report `PropertyNotImplemented`.
- **Dew heater / fan / tail LED**: cooled cameras expose an anti-fog dew heater, radiator fan, and the tail indicator LED through the **ToupTek Thermal Switch** device (see Switch Drivers) — `switchType: thermal`, bound by the camera's serial number (learned at the first connect; `cameraIndex` until then), sharing the camera's SDK handle so it runs alongside the camera. Elements are capability-probed per model.
- **StopExposure**: not supported (`CanStopExposure = false`); use `AbortExposure`. The SDK gives no frame when an exposure is stopped early (#4188).
- **Binning**: 1×/2×/3×/4×. The SDK needs an even sensor-ROI span and rounds the binned output down to an even size, so for an odd NumX/NumY the driver asks for the next even output size and crops; an odd full frame or an odd sub-frame touching the right/bottom edge gets its last row or column filled from its neighbour (issue #977).
- **FullWellCapacity / ElectronsPerADU**: both raise `PropertyNotImplemented`; the SDK exposes neither, and the true electron full well is a sensor-datasheet figure (see readout modes above for the ~51 ke⁻ / ~100 ke⁻ IMX571 modes).

</details>

### ZWO

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| ASI120MM Mini | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/ASI/ASI120MM%20Mini/) |
| ASI174MM Mini | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/ASI/ASI174MM%20Mini/) |
| ASI178MC | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/ASI/ASI178MC/) |
| ASI2600MC Pro | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/ASI/ASI2600MC%20Pro/) |
| ASI2600MM Pro | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/ASI/ASI2600MM%20Pro/) |
| ASI290MM Mini | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/ASI/ASI290MM%20Mini/) |
| ASI294MC Pro | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/ASI/ASI294MC%20Pro/) |
| ASI462MM | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/ASI/ASI462MM/) |
| ASI533MC Pro | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/ASI/ASI533MC%20Pro/) |
| ASI585MC Pro | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/ASI/ASI585MC%20Pro/) |
| ASI6200MM Pro | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/ASI/ASI6200MM%20Pro/) |
| ASI662MC | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/ASI/ASI662MC/) |

<details>
<summary><strong>ZWO Driver Notes</strong></summary>

- **SDK**: ZWO ASI Camera SDK Version 1.42 (build target)
- **Connection**: USB (requires libusb-1.0)
- **ASI533MC Pro and ASI120MM Mini validation**: the committed reports are ConformU 4.6.0-rc.1 (build 56430) runs on Linux arm64 (Raspberry Pi 5, over localhost) with ASI Camera SDK 1.42, 2026-12-15, on a test build of branch `deps/zwo-sdks-onstep-ref` at `4086531d2` (issue #3661): 0 errors, 0 issues, all members within timing targets. A 6.0 run with ConformU 4.6.0-rc.1 and ASI Camera SDK 1.41 (2026-12-05, AlpacaBridge 6.0.0-beta.8, tag `v6.0.0-beta.8`, `8bfe5b2a4`) was also 0 errors, 0 issues, all members within timing targets. So was a run on AlpacaBridge 7.0.0-beta.5 (2026-12-24, tag `v7.0.0-beta.5`, `f2b060370`) with ASI Camera SDK 1.41; its reports are on `stable/7.0`.
- **ASI178MC validation**: ConformU 4.5.2 on a user's Raspberry Pi 5 (Debian 13, AlpacaBridge 5.1.0 nightly `g7f037d8`, 2026-10-18, issue #1299): 0 errors, 0 issues, all members within timing targets.
- **ASI6200MM Pro validation rig**: Orange Pi 6, Armbian 26.8.3 trixie arm64, USB 3, ASI Camera SDK 1.41.0.0. The linked report is a ConformU 4.6.0-rc.1 (build 56430) run on 2026-11-01 against the issue #1667 fix at PR #1952 head `5d46b9de`, with the camera and its dew heater switch sharing one open through the shared open table: 0 errors, 0 issues, 0 warnings, all members within timing targets. ConformU ran on the board over localhost against a test build; nothing was installed. A ConformU 4.5.3 regression run at commit `0170dcc2` on 2026-11-02 also gave 0 errors and 0 issues for the camera and the switch; it is not a committed report, and ConformU starts no pulse on this camera, so it does not cover the `IsPulseGuiding` fix. ConformU never unplugs the camera, so neither run says anything about replug. Replug results on this rig: a bare cable pull is not recognised. In two attempts the first per-device call after the camera was physically unplugged returned a generic SDK error (`ASI_ERROR_GENERAL_ERROR`, reported as error 1280) in one and success in the other, never a removal code, and `Connected` stayed true. At `0170dcc2` (2026-11-02), after a replug, Disconnect then Connect of the camera and of the dew heater switch, in either order, recovered both and a full 9576x6388 frame downloaded; a switch left connected answered `NotConnected` until it was reconnected too. A pull during a 10 s exposure left `Connected` true, and the exposure failed with error 1280 6.4 s after the pull, after two retries. Earlier runs: ConformU 4.5.3 on 2026-11-01 on the code merged in #1935; clean commit `cae4b7ff`, 2026-10-23, and 2026-10-25 on `75b437f5` plus the issue #1480 USB-bandwidth working patch.
- **Cable-pull detection (issue #1667)**: Rig check 2026-11-03 (CM4, Debian 13 trixie arm64, ASI SDK 1.41.0.0, ASI2600MM Pro with its dew heater, then an ASI120MM Mini beside it, at commit `fa99a25e`): a pull during a 60 s exposure was answered as Exposing until the exposure's end, then `ASI_EXP_FAILED` on a camera no longer listed dropped the link within a second, with no retry; an idle pull was answered with success (temperature, cooler and state reads) until the next exposure, whose failure dropped the link within a second; the dew heater dropped its link on its next read; a Disconnect and Connect after each replug recovered the camera and the heater and a full frame downloaded; with the ASI120MM Mini open and mid-exposure, the 2600's loss and its enumeration check left the 120 connected, and its 90 s frame and the next one downloaded. Before this change, the same pull left `Connected` true (see the ASI6200MM Pro notes above).
- **ASI2600MM Pro validation**: the linked report is a ConformU 4.6.0-rc.1 (build 56430) run on 2026-11-03, run on the CM4 rig (Debian 13 trixie arm64, StellaVita board, ASI SDK 1.41.0.0) over localhost against a test build of PR #2006 head `e07c8ca6` (`main` with #2003 and #1668): 0 errors, 0 issues, 0 warnings, all members within timing targets. Earlier: ConformU 4.2.1.
- **StopExposure**: ends the exposure and returns the frame, with the time exposed as `LastExposureDuration` (#4188). A stop in the first 0.5 s waits until then, because the camera gives no frame for an earlier one. An exposure of 1 s or less runs to its end; on the ASI120MM Mini one of 3 s usually does too (5 of 6 stops, 2026-12-28).
- **Camera identity**: a saved camera binds by its serial number, not by the SDK's enumeration order, which can change across a reboot. The first connect records `serialNumber` and `cameraName` in the entry (`cameraIndex` and `cameraId` stay as hints), so the device number keeps following the same camera. A body whose serial cannot be read binds by `cameraName`; two serial-less bodies of one model are told apart by `cameraIndex` only. An entry with no `cameraName` (a new entry, or one saved by a version that did not store it) opens each connected ZWO camera at its first connect to read its serial; while another program holds a camera (for example a guiding app on the same host) that open fails, so the entry binds by model name plus `cameraIndex` like a serial-less body, and binds by serial once a later connect can read the serial. The UniqueID does not follow the serial: like every configured device, the camera reports the ID stored in its entry (a minted GUID, or a kept `ZWO_UID_`; decision 0018), connected or not. Behaviour with a guider running is not checked on hardware.
- **Dew Heater**: Exposed as a Switch device (`switchType: dewheater`) when the camera reports the SDK control `ASI_ANTI_DEW_HEATER`. Use `cameraId` or `cameraIndex` to bind to the target camera.
- **Validated models**: the table above is the list; every validated row links to its own ConformU report, which carries the ConformU version and the pass counts for that camera (the run date is readable from the `LastExposureStartTime` lines in the report).

</details>

[↑ Back to top](#alpacabridge-supported-drivers)

## CoverCalibrator Drivers

The Remote Alpaca vendor (`remotealpaca`, issue #1753) serves the CoverCalibrator device of another Alpaca server through this one. `CoverState`, `CalibratorState` and `Brightness` are the values of the last poll of the other server; an open or close reads `CoverState` `Moving` at once, `CalibratorOn` and `CalibratorOff` read `CalibratorState` `NotReady` until the next poll, and `HaltCover` is sent even while the polls fail. ConformU 4.6.0-rc.1 passes it with no errors, warnings or issues against the ASCOM Alpaca Simulators 0.4.0 through this server on the Raspberry Pi 5 rig on the 7.0 code (`stable/7.0` 044689d86, 2026-12-15, `AlpacaCore/conformu/Remote Alpaca/OmniSim/OmniSim-covercalibrator-Linux-arm64.txt`); a run on 2026-11-30 was also clean; a simulator is not hardware, so it has no row here yet.

### Deep Sky Dad

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| FP2 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/DeepSkyDad/FP2/) |

<details>
<summary><strong>Deep Sky Dad CoverCalibrator Driver Notes</strong></summary>

- **Protocol**: from INDI's open-source `deepskydad_fp` driver (`indilib/indi`, `drivers/auxiliary/deepskydad_fp.cpp`). Commands are `[XXXX]` and replies are framed `(...)`; `[GFRM]` identifies the panel (`DeepSkyDad.FP2`).
- **Connection**: native USB CDC port (`/dev/ttyACM*`), 115200 8N1. An explicit port is recommended; auto-detect probes only ports whose USB descriptor names Deep Sky Dad.
- **Cover**: `OpenCover`/`CloseCover` start the flap and return at once; `CoverState` reads `Moving` until a poll shows the flap stopped at the wanted end (11 s each way on the FP2). A flap that stops part-way or is still moving after 90 s reads `Error`, and `CoverMoving` throws, until the next cover command. The protocol has no stop command, so `HaltCover` throws `MethodNotImplemented` and the move stays reported ([decision 0030](docs/decisions/0030-cover-move-truth.md)).
- **Calibrator**: brightness 0-4096; `CalibratorOn` and `CalibratorOff` are synchronous: `CalibratorState` reads `Ready` when `CalibratorOn` returns and `Off` when `CalibratorOff` returns.
- **Tested model**: Deep Sky Dad FP2 on Linux arm64 (Raspberry Pi, Debian 13). The FP1 code path is from INDI and not run on hardware.
- **ConformU**: 4.6.0 — 0 errors, 0 issues, 0 timing issues. 7.0 re-validation: ConformU 4.6.0 (build 56430) on Linux arm64 against AlpacaBridge 7.0.0-beta.2 (tag `v7.0.0-beta.2`, `dce3971d4`), 2026-12-12: 0 errors, 0 issues, 0 timing issues (issue #3488; OpenCover 11.5 s, CloseCover 9.5 s).

</details>

### Gemini

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| Astro Flat Panel Cover Lite | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/Gemini/Astro%20Flat%20Panel%20Cover%20Lite/) |
| Astro Automatic FlatPanel v2 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/Gemini/Astro%20Automatic%20FlatPanel%20v2/) |
| Motorized Flat Panel V3 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/Gemini/Motorized%20Flat%20Panel%20V3/) |

<details>
<summary><strong>Gemini CoverCalibrator Driver Notes</strong></summary>

- **Protocol**: reverse-engineered from the vendor's Windows control app (no SDK or published spec). ASCII commands `">X#"`/`">Xnnn#"`, 9600 baud 8N1. Replies are `"*"` + echoed command letter + payload + `"#"` (e.g. `>V#` → `*V206#`); `>S#` is the exception, replying three single-digit flags (`*S111#`) rather than one combined number.
- **Connection**: USB. The panel's controller is an ESP32-class board using Espressif's native USB-serial/JTAG stack (by-id name `usb-Espressif_USB_JTAG_serial_debug_unit_...`), not a CH340/CH341 adapter. Auto-detection scans `/dev/serial/by-id/` for CH340/CH341/generic USB-serial names as well as `Espressif`, then probes with the `>H#` identity handshake. The scan also checks all numbered `ttyUSB` and `ttyACM` ports whose USB descriptors match.
- **Cover**: no motorized cover on this model — `OpenCover`/`CloseCover`/`HaltCover` check the connection first (`NotConnected` while disconnected), then throw `MethodNotImplemented`, and `CoverState` always reports `NotPresent`.
- **Tested model**: Gemini Astro Flat Panel Cover Lite (firmware 206) on Linux arm64.
- **ConformU**: 4.4.0 — 0 errors, 0 issues, 0 timing issues.

</details>

<details>
<summary><strong>Gemini Astro Automatic FlatPanel v2 Driver Notes</strong></summary>

- **Protocol**: no vendor docs or hardware were available for this model — implemented entirely from INDI's open-source `GeminiFlatpanelRev2Adapter` (`indilib/indi`, `drivers/auxiliary/gemini_flatpanel_adapters.{h,cpp}`). Shares the `">X#"`/`">Xnnn#"` wire syntax and light/brightness commands (`>L#`/`>D#`/`>B<value>#`/`>J#`) with the Lite model above; adds a real motorized cover (`>O#`/`>C#`) and a different `>S#` status reply layout (`*S<2-digit id><motor><light><cover>#`).
- **Connection**: USB, 9600 baud 8N1. Selected via a `flatPanelModel` config field (`"lite"`/`"v2"`) on the same `gemini`+`covercalibrator` router slot as the Lite model; shares port auto-detection with the Lite driver.
- **Cover**: `OpenCover`/`CloseCover` block the wire for up to 30s until the hardware's exact completion reply (`*OOpened#`/`*CClosed#`) arrives, run on a background thread so the ASCOM async initiator returns immediately. Rev2 has no stop command, so `HaltCover` throws `MethodNotImplemented` and the move stays reported ([decision 0030](docs/decisions/0030-cover-move-truth.md)). A failed move makes `CoverMoving` throw.
- **Calibrator/cover port contention**: `CalibratorOn`/`CalibratorOff` share the same physical serial link and port-level mutex as `OpenCover`/`CloseCover`. Calling `CalibratorOn` while a cover move is in flight can block behind the cover's up-to-30s wire wait; **fixed by running `CalibratorOn`/`CalibratorOff` on a background thread** (mirroring the cover task) so the ASCOM initiator still returns immediately, with `CalibratorChanging`/`CalibratorState` correctly reporting `NotReady` while the background command is in flight. Caught by ConformU: the first `CalibratorOn` call, issued right after a `HaltCover` on a cover that was still physically moving, blocked the HTTP thread for 6+ seconds before this fix.
- **Tested model**: Gemini Astro Automatic FlatPanel v2 (firmware 408) on Linux arm64.
- **ConformU**: 4.5.0 — 0 errors, 0 issues, 0 timing issues.

</details>

<details>
<summary><strong>Gemini Motorized Flat Panel V3 Driver Notes</strong></summary>

- **Protocol**: the firmware INDI calls "Pro" (`GeminiFlatpanelProAdapter` in `indilib/indi`), confirmed against real hardware. Same `">X#"`/`">Xnnn#"` wire syntax and light commands as the other Gemini panels; identifies as `*HGeminiFlatPanelPro#`, reports status as `*S<motor>M<light>L<cover>C...#` (flags at fixed positions, extra fields ignored) and acknowledges `>O#`/`>C#` with the reached position (`*O405#`/`*C70#`) once travel completes (~10 s in August 2026, 18 to 22 s on the same unit on 2026-12-05).
- **Connection**: USB (CH340 adapter), 9600 baud 8N1. Selected via `flatPanelModel: "pro"` on the same `gemini`+`covercalibrator` router slot as the Lite and v2 models; shares port auto-detection with them.
- **Cover**: `OpenCover`/`CloseCover` run on a background thread and report `Moving` until the hardware acknowledges; `HaltCover` throws `MethodNotImplemented` (as on v2). Extra manual-jog and set-position commands exist in the firmware but are outside the ASCOM CoverCalibrator interface and are not exposed.
- **Calibrator**: the firmware takes ~125 ms per light command, so a toggle (`>L#`/`>D#` plus `>B<n>#`) completes in ~250 ms; `CalibratorOn`/`CalibratorOff` return with the state already applied unless a cover move is holding the serial link.
- **Tested model**: Gemini Motorized Flat Panel V3 (firmware 107) on Linux arm64 (Raspberry Pi, then a ToupTek StellaVita CM4 for the 6.0 run).
- **ConformU**: 4.6.0-rc.1 (build 56430) on 6.0.0~beta8, 2026-12-05: 0 errors, 0 warnings, 0 issues, 0 timing issues (OpenCover 18.4 s, CloseCover 20.1 s). It replaced the 4.5.0 run of 2026-08-25 (and is replaced by the 7.0 run below).
- **7.0 validation (#3481)**: ConformU 4.6.0-rc.1 (build 56430) on the ZWO AirPlus RK3568 (Debian 13 trixie arm64) over localhost, firmware 107, CH340 on auto-detect, 2026-12-14. `stable/7.0` at `044689d86` passed clean (auto-detect Connect 2.6 s), and so did the #3481 fix build on top of it (OpenCover 18.6 s, CloseCover 20.8 s, slowest FAST member `DeviceState` at 0.020 s); the committed report is the fix-build run. On `044689d86` a cable pull left `Connected` true for 15 s, until a `CoverState` read met the dead port: the panel has no poll, so an idle pull failed nothing. With the fix, `Connected` read false 146 ms after the last true read and within the second the kernel logged the disconnect, with no command sent: one ERROR "Flat panel link lost on <by-id port>: Serial link lost (device node gone) (port released)", every member `NotConnected` "Gemini flat panel link lost; Connect again once the panel is back", `DeviceState` empty, the reason in the device list. After the replug one Connect, with no Disconnect first, relinked it in 2.6 s (on both builds) with the cover Closed and the light Off. The Power & Data Hub half of #3481 is in the Gemini Switch Driver Notes.

</details>

### PrimaLuceLab

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| ALTO-1 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/PrimaLuceLab/ALTO-1/) |
| ALTO-2 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/PrimaLuceLab/ALTO-2/) |
| ALTO-3, ALTO-3L | USB |  | untested (same driver) |
| GIOTTO 120 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/PrimaLuceLab/GIOTTO%20120/) |
| GIOTTO 150 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/PrimaLuceLab/GIOTTO%20150/) |
| GIOTTO 220 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/PrimaLuceLab/GIOTTO%20220/) |
| GIOTTO 255 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/PrimaLuceLab/GIOTTO%20255/) |
| GIOTTO 320 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/PrimaLuceLab/GIOTTO%20320/) |

<details>
<summary><strong>PrimaLuceLab CoverCalibrator Driver Notes</strong></summary>

- **Protocol**: PrimaLuceLab JSON serial protocol at 115200 8N1 over the ALTO's CP2102N bridge (no SDK), the focuser's framing; commands from INDI's `alto.cpp`, summary in `AlpacaCore/external/PrimaLuceLab/ALTO-protocol.md`. One driver for ALTO-1, ALTO-2, ALTO-3 and ALTO-3L; the ALTO-3 and ALTO-3L are untested.
- **Connection**: the ALTO's own USB port, explicit or auto-detect by ALTO index. A GIOTTO flat panel plugged through the ALTO's USB and 12 V passthrough is a separate USB serial device on its own port; this driver never talks to it.
- **Cover**: `OpenCover` moves to the calibrated open position (100), `CloseCover` to the closed one (0); both return at once and `CoverState` reads `Moving` until a poll shows the motor stopped at the wanted end. A cover that stops part-way, or is still moving after 120 s, reads `Error`, and `CoverMoving` throws, until the next cover command. `HaltCover` sends the ALTO's stop, up to three times when it gets no answer, and throws when the ALTO never accepts it. The ALTO is calibrated in PrimaLuceLab's software; this driver never sends calibration.
- **Calibrator**: not present (`CalibratorState` `NotPresent`; the brightness members are not implemented). Add the GIOTTO as its own device.
- **Tested models**: ALTO-1 (`MODNAME` `ALTO1`) and ALTO-2 (`ALTO2`), firmware 1.03.11, each with a GIOTTO behind its USB hub. A full travel takes about 35 s and 36 s.
- **ConformU**: 4.6.0 (build 56430) on a Raspberry Pi (Debian 13, arm64) over localhost, 2026-12-07: 0 errors, 0 issues, 0 timing issues on both units (OpenCover 35.0 s and CloseCover 34.6 s on the ALTO-1; 36.5 s and 36.1 s on the ALTO-2). 7.0 re-validation: ConformU 4.6.0 (build 56430) on Linux arm64 against AlpacaBridge 7.0.0-beta.2 (tag `v7.0.0-beta.2`, `dce3971d4`), 2026-12-12: 0 errors, 0 issues, 0 timing issues on the ALTO-1 (firmware 1.03.11) and the ALTO-2 (issue #3485).
- **GIOTTO flat field panel**: `primaluceCoverModel` `giotto`, on the panel's own USB port; commands from INDI's `giotto.cpp`, summary in `AlpacaCore/external/PrimaLuceLab/GIOTTO-protocol.md`. `CalibratorOn(b)` sets the level, then the light; `CalibratorState` is `NotReady` while the panel fades (about 0.5 s). `MaxBrightness` is the unit's own (114 on every size tested). The cover is not present.
- **GIOTTO ConformU**: 4.6.0 (build 56430) on the same Raspberry Pi, every GIOTTO size: the 120, 150 and 255 on 2026-12-08, the 220 and 320 on 2026-12-09 (all firmware 1.03.09, `MaxBrightness` 114): 0 errors, 0 warnings, 0 issues, 0 timing issues on each (`CalibratorOn` 0.6 s or 1.1 s per level, the fade; `CalibratorOff` at once). 7.0 re-validation: ConformU 4.6.0 (build 56430) on Linux arm64 against AlpacaBridge 7.0.0-beta.2 (tag `v7.0.0-beta.2`, `dce3971d4`), 2026-12-12: 0 errors, 0 warnings, 0 issues, 0 timing issues on all five sizes (issue #3486).

</details>

### WandererAstro

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| WandererCover V4 (Pro / EC / EC-IR) | USB/Serial | ✓ | [ConformU Validation](AlpacaCore/conformu/WandererAstro/WandererCover%20V4/) |

<details>
<summary><strong>WandererAstro CoverCalibrator Driver Notes</strong></summary>

- **Protocol**: WandererCover V4 ASCII serial protocol, firmware ≥ 20250405 (no SDK required). Docs in `AlpacaCore/external/WandererAstro/`.
- **Connection**: USB/Serial (CH340 adapter, fixed **19200 baud, 8N1**). Auto-detection supported.
- **Auto-detection**: Scans `/dev/serial/by-id/` for CH340/CH341 USB-serial devices (vendor `1a86`) and listens for the continuously-streamed status frame identifying a `WandererCover` model (another version connects under a generic name, unvalidated). The scan also checks all numbered `ttyUSB` and `ttyACM` ports whose USB descriptors match.
- **Cover + calibrator**: motorized dust cover (`OpenCover`/`CloseCover`) plus EL flat panel (`CalibratorOn`/`CalibratorOff`, brightness 0–255).
- **HaltCover**: the protocol has no halt command, so `HaltCover` throws `MethodNotImplemented` and `CoverState`/`CoverMoving` report the move for as long as it runs ([decision 0030](docs/decisions/0030-cover-move-truth.md)).
- **Tested model**: WandererCover V4 Pro (firmware 20250504) on Linux arm64 (Debian 13).
- **ConformU**: 4.3.0 — 0 errors, 0 issues, 0 timing issues.

</details>

[↑ Back to top](#alpacabridge-supported-drivers)

## Dome Drivers

The Remote Alpaca vendor (`remotealpaca`, issue #1753) serves the Dome device of another Alpaca server through this one. `Slewing`, `Azimuth` and `ShutterStatus` are the values of the last poll of the other server; a slew or shutter command sets `Slewing` true immediately, and a shutter command also sets `ShutterStatus` to Opening or Closing. Subsequent polls replace those values with the upstream readings. `AbortSlew` is sent even while the polls fail. ConformU 4.6.0-rc.1 passes it with no errors, warnings or issues against the ASCOM Alpaca Simulators 0.4.0 through this server on the Raspberry Pi 5 rig on the 7.0 code (`stable/7.0` 044689d86, 2026-12-15, `AlpacaCore/conformu/Remote Alpaca/OmniSim/OmniSim-dome-Linux-arm64.txt`). A run on 2026-11-30 had no passing report: the simulators report `Slewing` false while their shutter moves, and the proxy served that value before shutter commands set `Slewing` true at once (#3156). A simulator is not hardware, so it has no row here yet.

[↑ Back to top](#alpacabridge-supported-drivers)

## FilterWheel Drivers

The Remote Alpaca vendor (`remotealpaca`, issue #1753) serves the FilterWheel device of another Alpaca server through this one. `Position` is the value of the last poll of the other server, -1 while its wheel turns, and a `Position` write reads -1 at once; the filter names and focus offsets are the other server's, read at each Connect. ConformU 4.6.0-rc.1 passes it with no errors, warnings or issues against the ASCOM Alpaca Simulators 0.4.0 through this server on the Raspberry Pi 5 rig on the 7.0 code (`stable/7.0` 044689d86, 2026-12-15, `AlpacaCore/conformu/Remote Alpaca/OmniSim/OmniSim-filterwheel-Linux-arm64.txt`); a run on 2026-11-30 was also clean; a simulator is not hardware, so it has no row here yet.

### iOptron

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| iEFW-15 (5 slots) | USB/Serial | ✓ | [ConformU Validation](AlpacaCore/conformu/iOptron/iEFW-15/) |
| iEFW-18 (8 slots) | USB/Serial | ✓ | [ConformU Validation](AlpacaCore/conformu/iOptron/iEFW-18/) |

<details>
<summary><strong>iOptron Filter Wheel Driver Notes</strong></summary>

- **Protocol**: iEFW serial protocol (`:DeviceInfo#`, `:FW1#`, `:WP#`, `:WMnn#`), no SDK required. Reference: INDI `drivers/filter_wheel/ioptron_wheel.cpp`.
- **Connection**: USB/Serial via the built-in Prolific PL2303 bridge (067b:23a3), fixed 115200 baud. Auto-detection supported.
- **Tested models**: iEFW-15 (model code 99, 5 slots) and iEFW-18 (model code 98, 8 slots), firmware 100 / `:FW1#` 241010241010, on Raspberry Pi, Linux arm64, ConformU 4.5.0: 0 errors, 0 issues, all members within timing targets for both
- **7.0 re-validation (iEFW-15)**: ConformU 4.6.0-rc.1 on 2026-12-19 against `stable/7.0` at d916e99 (7.0.0~beta3 version string), a second iEFW-15 unit (model code 99) on a community Raspberry Pi 4 over its PL2303 link: 0 errors, 0 warnings, 0 issues, all members within timing targets. Hardware checks on the same build: a move racing a Disconnect answered OK or `NotConnected` in all 36 rounds (never a missing slot count); a USB pull read `Connected` false in the same 200 ms sample the tty vanished, then Position answered `NotConnected` ("link lost; Connect again once the wheel is back"); after the replug one Connect relinked and a move landed on its slot
- **Auto-detection**: Scans `/dev/serial/by-id/` and raw serial ports for Prolific adapters and probes with the `:DeviceInfo#` handshake; a code naming another iOptron product is refused and any other connects (an unlisted code under a generic name, unvalidated, with the slot count of the configured model), so an iOptron mount or iEAF/iAFS focuser on the same chip class is skipped.
- **Model / slot count**: the web UI Model selector (iEFW-15 / iEFW-18) sets the reported device name and pre-selects the slot picker; the slot count actually used is read from the wheel's model code at connect (a mismatch is logged as a warning).
- **Filter names / focus offsets**: filter names are stored in the AlpacaBridge config (`filterNames`, as for the ZWO EFW). Focus offsets have no config field: offsets stored on the wheel (`:WF`, set via iOptron's own software) seed `FocusOffsets` at connect unless a client has already written them, a client's `FocusOffsets` write lasts until the server restarts, and nothing is written back to the wheel (Player One convention).
- **Position**: reports `-1` while the wheel is moving, per the ASCOM IFilterWheel contract.
- **Known hardware limitation**: the wheel's IR slot sensor stays lit whenever the wheel has power, independent of commands or polling, so the driver cannot switch it off (no such command exists; iOptron says a board revision is needed). If dark frames show a leak, shield the sensor window from the aperture side with black flocking or opaque tape.
- **iEFW-18 is 8 usable slots, not the 9 advertised**: it is two stacked 5-slot wheels, each with one unthreaded open slot so the other wheel's filter can be selected, giving 8 filter positions. The firmware reports 8 (model code 98) and the driver follows the firmware. A filter change may rotate both wheels, so some moves take noticeably longer than others.

</details>

### Player One

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| Phoenix Wheel (PW8) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/Player%20One/PW8/) |

<details>
<summary><strong>Player One FilterWheel Driver Notes</strong></summary>

- **SDK**: Player One FilterWheel SDK v1.2.3 (`libPlayerOnePW`, separate library from the camera SDK)
- **Connection**: USB
- **Tested model**: Phoenix Wheel PW8 (8-position) on Linux arm64
- **ConformU**: validated with ConformU 4.3.0 (0 errors, 0 issues, 0 timing issues). The committed report is from ConformU 4.6.0-rc.1 (build 56430) on the ZWO AirPlus RK3568 over localhost against the #3644 fix build, 2026-12-13 (the 7.0 RC, 4ad851afc, also passed clean the same day): 0 errors, 0 issues, 0 timing issues.
- **7.0 rig check (#3467)**: a pulled wheel crashed the server on the RC (SDK 1.2.3 writes to a NULL handle when its retry cannot reopen the device, #3644); with the wrapper's USB presence check the wheel is lost 0.75 s after a pull at rest and 38 ms after one mid-move, the server stays up, and a Disconnect and a Connect after the replug relink it (ZWO AirPlus RK3568, 2026-12-13).
- **6.0 rig check (#2139)**: `Position` stays fast while the wheel moves (#1072): over four moves of 2.1 to 4.6 s, 3,485 `Position` reads answered in at most 64 ms (median 4 ms), each -1 or the target slot.
- **Filter names / focus offsets**: per-slot aliases and focus offsets stored on the wheel (set via Player One's own software) are read as defaults at connect; `filterNames` from the AlpacaBridge config overrides them and nothing is written back to the wheel.
- **Position** reports −1 while the wheel is rotating, per the ASCOM IFilterWheelV3 contract.

</details>

### QHY

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| miniCam8M CFW (integrated, 8-slot) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/QHY/miniCam8M%20CFW/) |
| QHYCFW3 (standalone over USB, 5/7/8/9-slot S/M/L/XL) | USB serial (CP2102) | ✓ | [ConformU Validation](AlpacaCore/conformu/QHY/QHYCFW3/) |

<details>
<summary><strong>QHY FilterWheel Driver Notes</strong></summary>

- **SDK**: QHY CCD SDK 26.07.28.10 (shared with the QHY camera driver)
- **Connection**: USB — controlled through the SAME physical handle as its paired QHY camera (not a separately enumerable device); the camera and filter wheel driver share one `OpenQHYCCD` via a reference-counted handle in `QHYSDKWrapper`, and can be connected/disconnected independently.
- **Tested model**: miniCam8M integrated CFW (8-slot) on OPi6 (Armbian trixie arm64), SDK 26.07.28.10, the `v6.0.0-beta.6` release `.deb` (`stable/6.0` at `c40c1b4b9`), 2026-11-28 UTC. Earlier: issue #1985 branch build 5.0.2 on upstream `df19d077`, 2026-11-05.
- **ConformU**: 4.6.0-rc.1 (build 56430) — 0 errors, 0 issues, 0 warnings and 0 timing violations.
- **USB cable pull (#1985, #3254, #3526, #3878)**: on SDK 26.07.28.10 every call on a pulled camera answers the generic `QHYCCD_ERROR` (-1), never `QHYCCD_ERROR_DEVICELOSE` (-3). The driver finds the pull from sysfs instead: a settled `Position` read checks at most once a second whether the camera's USB device is gone or renumbered (no SDK call), and the wheel calls make the same check before reaching the SDK. The driver is also told by libusb which camera was unplugged, so unplugging a second QHY camera does not affect the wheel. Either way the wheel becomes a lost link (`Connected` false, `NotConnected` with the reason) and lets go of the shared handle, so a Connect of the camera alone after a replug opens a new one. A pull during a move's status read crashed the whole server inside the SDK (#3878, rig 2026-12-21 and 2026-12-22), because the SDK deletes the camera on its own thread while the call still uses it. The driver now makes the SDK wait for our calls in progress before it does that, and asks the wheel for its slot at most every 500 ms during a move, as QHY's own ASCOM driver does. Disconnect and Connect after a replug relinks without a service restart. Rig check 2026-12-21 (miniCam8M, before the 500 ms change): with the wheel idle, the pull was found about 1 s after the kernel's disconnect and the camera alone reconnected after the replug in 2.1 s; a pull during a move crashed the server (1 of 1). Rig check 2026-12-22 (with the 500 ms change, without the wait): 11 of 11 moves arrived, the idle pull and the camera's reconnect passed, and a pull during a move crashed the server in 2 of 4. Rig 2026-12-22 with the unplug callback (miniCam8M, 0fa27ce27, 15 pulls, one server process): no crash in 10 pulls during a move, of which 2 or 3 landed inside a status read (the 2 that did on the build before it both crashed); a pull during a 60 s exposure, two during short frames, one during a Connect and one during a Disconnect also left the server up, and the camera and the wheel reconnected after a replug. Not checked on hardware: two QHY cameras at once.
- **USB recovery evidence (#1211)**: the [supplemental wheel report](AlpacaCore/conformu/QHY/miniCam8M%20CFW/Linux-arm64-usb-recovery.txt) passed ConformU 4.5.1 with all timing targets met after shared camera/wheel power-loss recovery on the stable-based all-vendors candidate with SDK 26.06.04.16. It does not validate the rebased build or main's SDK 26.07.28.10; see [build provenance and limits](docs/qhy-usb-recovery.md#final-all-vendors-recovery-and-conformance-result).
- **Standalone QHYCFW3 over USB** (`wheelType: cfw3-usb`, no SDK): the wheel's own USB socket is a Silicon Labs CP2102 serial bridge at 9600 baud speaking QHY's bare-ASCII protocol (goto `0`..`F`, `VRS`, `MXP`, `NOW`). Set the wheel's internal mode switch to USB mode (red LED flash at power-on); in 4-pin mode it ignores USB commands. Opening the port resets the wheel, which then homes for about 17 seconds before it will talk, so the first connect after AlpacaBridge starts takes about 18 seconds and exceeds the 5 second Platform 7 `Connect` budget ConformU applies; the port is then held open and later connects are immediate. The ConformU run below was made with the wheel connected once beforehand in the web UI, which is the recommended way to start any client session. Slot count and firmware date are read from the wheel at connect. Auto-detect probes every CP210x adapter on the machine and resets each one; prefer an explicit serial port when other CP210x devices are attached. Tested model: 7-slot CFW3, firmware 20181114, validated with ConformU 4.5.1 on Linux arm64 (IFilterWheelV3). The committed report is from ConformU 4.6.0-rc.1 (build 56430) on the ZWO AirPlus RK3568 (Debian 13 trixie arm64) over localhost, 2026-12-15, against `stable/7.0` `384ad6bed` (with the #3665 link fix) plus this message change: 0 errors, 0 issues, 0 timing issues. Protocol notes: `AlpacaCore/external/QHY/QHYCFW3-USB-protocol.md`.
- **6.0 rig check, standalone QHYCFW3 (#2136)**: a Disconnect during a move returned in 0.1 s, then `Position` answered `NotConnected` and `DeviceState` was an empty list (#1699, three rounds); the next Connect took 0.4 s and read the slot the wheel had finished on. With the USB cable pulled mid-move, the driver saw the loss at the kernel's USB disconnect (within 2 ms), released the port and logged the move as failed; `Connected` read false and `Position` answered `NotConnected` ("Filter wheel link lost; set Connected false then true to reconnect", #2065). After the replug one Connect relinked in 19.3 s (the wheel's reset and home) at slot 1, and the next move finished. A goto that times out with the link still up (`Position` raising the kept failure, #1475) could not be produced on the hardware; `test_qhy_cfw3_filterwheel.cpp` covers it with a silent fake wheel.
- **7.0 rig check, standalone QHYCFW3 (#3465)**: the 7-slot CFW3 (firmware 20181114) on auto-detect, wheel index 0, ConformU clean as above (moves up to 3.1 s, slowest FAST member `FocusOffsets` 0.052 s). The first auto-detect Connect after a restart took 35-38 s (three restarts) (the scan's probe and the connect's own open each reset the wheel, as described above); later Connects reused the held port in about 0.44 s and a Connect while connected answered in 33 ms. A USB pull with the wheel idle: on `stable/7.0` `044689d86` `Connected` stayed true for 23 s until a move found the loss; with the #3665 fix it read false 145-146 ms after the last true read with no command sent (two pulls) ("Serial link lost (device node gone)", port released), and `Position` and a move answered `NotConnected` ("Filter wheel link lost; Connect again once the wheel is back") with `DeviceState` empty. After each replug one Connect, with no Disconnect first, relinked in 15.2-16.4 s (the reset and home) and the next move finished in about 2 s. The integrated-wheel checks need a QHY camera with a 4-pin filter wheel port and were not run on this rig.
- **Position caching**: `GetQHYCCDCFWStatus` is a ~100-130ms hardware round trip on this SDK, which blows the ASCOM FAST (0.1s) target for the first `Position`/`DeviceState` read after `Connect`. The driver does one warm-up read during `Connect` (charged against the 1.0s STANDARD budget) and caches the settled position afterward. The cache is served only when no move is outstanding — while a move is pending, the driver reads the wheel at most every 500 ms (`Position` answers `-1` in between, so an arrival shows up to about half a second late) and compares each reading against the commanded target before caching, because this SDK does **not** report a distinct "moving" sentinel the way ToupTek's does: `GetQHYCCDCFWStatus` reports the wheel's actual passing position throughout the physical rotation (including intermediate slots and occasional `-1`) until it settles. A live read taken mid-move that doesn't match the commanded target is masked to `-1` rather than passed through raw — otherwise a client polling during the move can read a real but unrelated transit slot and mistake it for an erroneous arrival — and caching the first post-move reading unconditionally would still freeze `Position` at a stale value and the wheel would never appear to arrive.

</details>

### ToupTek

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| AFW-M (5/7-slot) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ToupTek/AFW-M/) |

<details>
<summary><strong>ToupTek FilterWheel Driver Notes</strong></summary>

- **SDK**: ToupTek toupcamsdk 2026-05-19 (shared with the ToupTek camera and focuser drivers)
- **Connection**: USB (enumerated by the toupcam SDK via `TOUPCAM_FLAG_FILTERWHEEL`; standalone AFW-M, not a camera-integrated wheel)
- **Tested model**: AFW-M 7-slot on Linux arm64 (wheel firmware `FILTERWHEEL01A_V202_20250903.iic`)
- **ConformU**: 4.3.0 — 0 errors, 0 issues, 0 timing issues. 4.5.3 — re-validated on SDK 60.31488.20260519 (ToupTek StellaVita, Raspberry Pi CM4, PR #1147, 2026-10-25): 0 errors, 0 issues, 0 timing issues. 4.6.0-rc.1 (build 56430) — re-validated at 6.0.0-beta.8 on the same board and SDK (#2133, 2026-12-05): 0 errors, 0 issues, 0 timing issues. 4.6.0-rc.1 (build 56430) — re-validated at 7.0 on the ZWO AirPlus RK3568 (Debian 13 trixie arm64), SDK 60.31488.20260519, 2026-12-13, the #3643 fix build on `stable/7.0` (`94e43b744` plus the Player One wheel changes; the AFW driver is as at `94e43b744`, which has #3637), ConformU on the board against localhost (#3466): 0 errors, 0 issues, 0 timing issues on a connection whose moves landed. The first run opened the wheel fresh and met the reconnect hang below: every move raised the 15 s error. 4.6.0-rc.1 (build 56430) — re-validated with the #3420 fix (no home at connect, a move inside 6 s of the open held until then, 2 s move settle) on the same board and SDK, 2026-12-19, ConformU on the board against localhost: 0 errors, 0 issues, 0 timing issues; this is the linked report.
- **6.0 rig check (#2133)**: `Position` stayed fast while the wheel moved (101 reads, 93 of them mid-move: median 1.6 ms, slowest 3.6 ms, #1072), and repeated disconnect, reconnect and move cycles returned only a slot, −1 or `NotConnected`, never a crash or a stale handle (#2037).
- **A move right after a connect, or right after another move, no longer hangs (#3420).** The wheel drops a move sent within a few seconds of the SDK open, although it already reads a slot, so a move sent within 6 s of the open is held and sent when the 6 s are up, with `Position` reading −1 meanwhile (rig, 2026-12-17: 16 of 16 open-then-move cycles landed at 6 s, 12 of 16 at 3 s, 0 of 16 at once; 2026-12-19: 8 of 8 reconnect-then-move-at-once cycles landed). Connect itself does not wait the 6 s out. It also reports each slot before it has finished centring, and a move sent then lands off centre and hangs, so `Position` reads −1 for 2 s after the wheel first reports the slot (rig, 2026-12-18). A move that has not landed after 15 s still makes `Position` raise an error that says to disconnect and connect the wheel.
- **7.0 rig check (#3466)**: a USB cable pull latched the `Position` fault at the third failed read (`Toupcam_get_Option(FILTERWHEEL_POSITION): E_GEN_FAILURE`, about 3 s after the kernel disconnect) with `Connected` true, and 30 s later the wheel was lost (`Connected` false, members `NotConnected` "ToupTek AFW did not answer for 30 s (...); Connect again when it answers", the text before #3776); Connect after the replug relinked in 0.37 s and a move landed. In 12 disconnect, connect and move cycles the reconnect hang below struck 7 times: every hung move raised the 15 s error with `Connected` true, and a disconnect and connect recovered the wheel. After each connect the wheel sat at slot 0; moves 0 to 3 and 0 to 6 always landed, moves 0 to 4 and 0 to 5 hung every time after the first cycle.
- **No homing at connect (#3420)**: the wheel homes itself at power-up (one full turn) and centres itself after an open. The driver reads the slot count and waits at most 1 s for a slot. If the wheel still turns, Connect completes, `Position` reads −1 until the wheel has settled, and a move is held until then (#4153); a wheel with no slot 15 s after the open makes `Position` raise an error. The driver no longer writes the slot count back or sends the home (`FILTERWHEEL_POSITION = -1`), which on the AFW-M jingles in place without turning and leaves the next move hanging, with ToupTek's own ASCOM driver as well. ToupTek's ASCOM driver also never homes at connect.
- **Position** reports −1 while the wheel is rotating, per the ASCOM IFilterWheelV3 contract.

</details>

### WandererAstro

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| SFW36S (8x36mm) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/WandererAstro/SFW36S/) |

<details>
<summary><strong>WandererAstro FilterWheel Driver Notes</strong></summary>

- **Protocol**: ASCII serial over CH340 USB-serial, 19200 8N1 (streamed 'A'-delimited status frames; no SDK)
- **Connection**: USB serial for control; the motor needs the separate 12 V DC input connected (without it the wheel acks a move and never turns; the driver fails that move after 30 s, #3469)
- **Tested model**: SFW36S 8x36mm (reports as `WSFW368`, firmware 20260124) on Linux arm64 — the SFW50/SFW50S (`WSFW508`) share the same 8-slot protocol
- **ConformU**: validated with ConformU 4.4.0. The 6.0 run (ConformU 4.6.0-rc.1 build 56430 on the ToupTek StellaVita, Raspberry Pi CM4, over localhost, against a 6.0.0-beta.8 build, 2026-12-05) had 0 errors, 0 issues and 0 timing issues. The committed report is the 7.0 run (#3469, below).
- **Minimum firmware**: 20260124 (older firmware predates the status-stream protocol; update via WandererEmpire)
- **Homing at connect**: the driver sends the automatic calibration command (`1500002`) once per connect, matching the vendor's INDI reference. The wheel homes at the start of the next move, so the first move after a connect takes longer: up to 19 s on the SFW36S, against under 7 s for later moves.
- **Position** reports −1 while the wheel is rotating, per the ASCOM IFilterWheelV3 contract.
- **6.0 cross-cutting check (#2145)**: while disconnected, `Position` answers `NotConnected` and `DeviceState` is an empty list (#1478); names and focus offsets answer from the driver's settings. `Position` stayed fast while the wheel moved (#1072, slowest read 3.5 ms). The wheel sends nothing while it moves, and the first move after a connect (up to 19.1 s) outlasted the 10 s link watchdog, so `Position` raised "communications compromised" near the end of that move; the watchdog now allows 30 s while a commanded move has not reported its slot.
- **A pulled USB cable on 6.0 is not a lost link**: the link fault latched 9.8 s after the pull, naming the read error (`Input/output error`), and `Connected` stayed true. Connect alone does nothing; Disconnect then Connect reopened the wheel on its new port node in 2.25 s. `main` drops `Connected` (#1988).
- **7.0 validation (#3469)**: ConformU 4.6.0-rc.1 (build 56430) on the ZWO AirPlus RK3568 (Debian 13 trixie arm64) over localhost, the SFW36S on firmware 2026-01-24 on auto-detect, 2026-12-14. The committed report is from the #3469 fix build (`8d7bb56e9`, on top of `stable/7.0` `044689d86`): 0 errors, 0 issues, 0 timing issues (slowest FAST member `FocusOffsets` at 0.051 s; moves 1.5-5.5 s). Auto-detect Connect took 1.74 s and read a live first frame (Position and DeviceState present at once). A pull while idle read `Connected` false 149 ms after the last true read (one ERROR "Wanderer filter wheel link lost on /dev/ttyUSB0: Serial link lost (errno 5) (port released)"); a move then answered `NotConnected` "Filter wheel link lost; Connect again once the wheel is back", `DeviceState` was empty and the reason stayed in the device list. A pull mid-ConformU, right after a move, lost the link within the same second. After each replug one Connect, with no Disconnect first, relinked it in 1.74 s with the status live. **A wheel with its 12 V off is not silent**: it acks a move, never turns, and keeps streaming its old slot, so the 30 s silence limit cannot be reached on hardware (the fake tests cover it) and, on `044689d86`, `Position` read -1 for minutes. With the fix a move that has not arrived within 30 s fails: `Position` raised "Filter wheel move to position 1 did not arrive within 30 s: the wheel still reports position 4 (check the wheel's 12 V power)" 30.25 s after the move, with `Connected` true, `DeviceState` empty and no link fault, until a move with the 12 V back cleared it and arrived in about 4 s.

</details>

### ZWO

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| EFW | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/EFW/) |

<details>
<summary><strong>ZWO FilterWheel Driver Notes</strong></summary>

- **SDK**: ZWO EFW SDK Version 1.8.6 (build target)
- **Connection**: USB (requires libusb-1.0)
- **USB replug**: Rig check 2026-11-03 (issue #1668; Raspberry Pi CM4 on a StellaVita board, Debian 13 trixie arm64, a ZWO EFW 7-slot wheel on USB 2, a test build of the #1668 branch): the connect left Position at its slot (no -1 for 10 s); a cable pull was answered by `EFW_ERROR_REMOVED` on the next `Position` read, which dropped the link at once (`Connected` false, `DeviceState` empty, one WARN with the serial and the last position); after the replug one Connect, with no Disconnect first, rebound the wheel by serial on its new USB device number, the connect moved nothing, and a move to slot 4 completed. This wheel answers `EFWGetPosition` before an open but refuses `EFWGetProperty` until it is open (a code outside the SDK enum), so the enumeration lists a slot by its id when its property read fails before the open (`read_zwo_efw_slots()`); the released 5.0.2 connected it the same way, and `main` before #1668 skipped it ("No ZWO EFW wheels detected").
- **6.0 rig check**: 2026-11-28 (issue #2116; Orange Pi 6, Armbian trixie arm64, a second ZWO EFW 7-slot wheel, firmware 3.0.9, the `v6.0.0-beta.6` release `.deb`): this wheel also refuses `EFWGetProperty` before the open and is listed by its id; a cable pull dropped the link at the next `Position` read, one Connect after the replug rebound it by serial, and three Disconnect/Connect rounds at Position 3 moved nothing (the replug itself power-cycles the USB-powered wheel, which homes to its first slot, Position 0). `Position` answered in under 2 ms throughout a full-span move (#1072), and the management listing shows the firmware once connected (#2077).
- **ConformU**: 4.6.0-rc.1 (build 56430), 0 errors / 0 warnings / 0 issues / 0 timing, 2026-11-28, run on the Orange Pi 6 rig over localhost against the `v6.0.0-beta.6` release `.deb` (`stable/6.0` at `c40c1b4b9`), 7-slot EFW, firmware 3.0.9. Earlier: 4.6.0-rc.1 on the CM4 rig (2026-11-03), 4.2.1 (2026-02). The committed report is the 7.0 run below.
- **7.0 validation (#3464)**: ConformU 4.6.0-rc.1 (build 56430) on the ZWO AirPlus RK3568 (Debian 13 trixie arm64) over localhost, 7-slot EFW, firmware 3.0.9, SDK 1.8.4, 2026-12-14, against a `.deb` built from `stable/7.0` at `f876f228e` (with the #3644 `--exclude-libs` that keeps the EFW archive's bundled hidapi private): 0 errors, 0 issues, 0 timing issues (slowest member a Move at 0.219 s); the committed report is this run. The `v7.0.0-beta.2` release `.deb`, which predates #3644, also passed clean the same day. With the USB cable pulled, the next `Position` read answered `NotConnected` "ZWO EFW 1f2121202b5e8811 was removed from USB; Connect again when it is back", `Connected` read false at the next poll 350 ms later, `DeviceState` was empty and one WARN logged the last position; after the replug one Connect, with no Disconnect first, relinked it in 1.4 s and a move landed (the same on both builds). Filter names set in the device config came back after a server restart; names and focus offsets written over Alpaca do not (they are held in memory only, and no wheel has a config field for focus offsets).

</details>

[↑ Back to top](#alpacabridge-supported-drivers)

## Focuser Drivers

The Remote Alpaca vendor (`remotealpaca`, issue #1753) serves the Focuser device of another Alpaca server through this one. `IsMoving` and `Position` are the values of the last poll of the other server; a `Move` reads `IsMoving` true at once, and `Halt` is sent even while the polls fail. ConformU 4.6.0-rc.1 passes it with no errors, warnings or issues against the ASCOM Alpaca Simulators 0.4.0 through this server on the Raspberry Pi 5 rig on the 7.0 code (`stable/7.0` 044689d86, 2026-12-15, `AlpacaCore/conformu/Remote Alpaca/OmniSim/OmniSim-focuser-Linux-arm64.txt`); a run on 2026-11-30 was also clean; a simulator is not hardware, so it has no row here yet.

### Astroasis

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| Oasis Focuser | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/Astroasis/Oasis%20Focuser/) |

<details>
<summary><strong>Astroasis Focuser Driver Notes</strong></summary>

- **Protocol**: Reverse-engineered USB HID vendor protocol (VID:PID 338F:A0F0). No vendor SDK is linked into AlpacaBridge — see `AlpacaCore/external/oasisastro/README.md` for the protocol reference recovered from the vendor's ASCOM driver installer.
- **Connection**: USB HID, via `hidapi`'s hidraw backend.
- **Configuration**: `hidPath` (explicit HID device path) or `focuserIndex` (0-based among enumerated Oasis focusers).
- **Capabilities**: Absolute positioning, halt, max-step/max-increment query, on-board temperature. `StepSize` and temperature compensation are not exposed by the device.
- **ConformU**: 4.4.0 — 0 errors, 0 issues, 0 timing issues on Linux arm64.

</details>

### Celestron

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| Focus Motor 94155-A for SCT and EdgeHD | USB/Serial (motor's own port) | ✓ | [ConformU Validation](AlpacaCore/conformu/Celestron/Focus%20Motor%2094155-A/) |
| Focus Motor 94155 for SCT and EdgeHD | USB/Serial (motor's own port) | ✓ | [ConformU Validation](AlpacaCore/conformu/Celestron/Focus%20Motor%2094155/) |

<details>
<summary><strong>Celestron Focuser Driver Notes</strong></summary>

- **Protocol**: Celestron AUX frames to device 0x12 at 9600 baud, on the motor's own USB port (no SDK). The AUX path through a Celestron mount is not supported.
- **Tested models**: 94155-A, the reissue with a notch in the body for the EdgeHD focal reducer, firmware 7.16.9300; and the earlier 94155 without the notch, firmware 7.15.8240. Both enumerate under the same serial name.
- **Configuration**: `portPath` (required; no auto-detect). The motor appears as `/dev/serial/by-id/usb-Celestron_Celestron_Focuser_MF_v1-if00`; use that path, since a `/dev/ttyUSB*` number can change when other USB devices are plugged in.
- **Calibration**: run the `Calibrate` action (about 5 minutes; `CalibrationStatus` answers `Calibrating`, `Calibrated` or `NotCalibrated`, `AbortCalibration` or Halt stops it). Aborting a calibration erases the motor's existing calibration, so the motor is uncalibrated until a full `Calibrate` finishes. An uncalibrated motor connects but refuses `Position`, `MaxStep` and Move. The Celestron Focuser Utility can erase the calibration when it closes. `Position` is `high limit - encoder`, so 0 is one end of the calibrated travel and `MaxStep` is the calibrated range.
- **Capabilities**: absolute Move (clamped to 0..MaxStep), Halt. A higher `Position` turns the focuser clockwise. No temperature sensor, temperature compensation or `StepSize`.
- **ConformU**: 4.5.2 (build 56139), 0 errors, 0 issues, 0 timing issues (2026-10-19, user-run on issue #896, PR head `d8f2020df2`, motor calibrated). AlpacaBridge ran on Linux arm64 (the OpenAstro Raspberry Pi image); ConformU itself ran on a Windows 11 x64 client over the LAN. ConformU cannot test `Action`: the same user checked `Calibrate`, `CalibrationStatus` and `AbortCalibration` by hand, and that a calibration made by INDI reads back the same `Position` and `MaxStep`.
- **ConformU (94155)**: 4.5.2 (build 56139), 0 errors, 0 warnings, 0 issues, 0 timing issues (2026-10-21, user-run on issue #896, a main build after the driver merged that reports DriverVersion 4.2.0; exact commit not recorded, motor calibrated). Same setup as the 94155-A run: AlpacaBridge on Linux arm64, ConformU on a Windows 11 x64 client. The same user checked by hand that Move, Halt, a recalibration (MaxStep 28093 against 28033 before) and the three calibration actions behave as on the 94155-A.

</details>

### Gemini

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| Gemini Automatic Astro Focuser Pro | USB/Serial | ✓ | [ConformU Validation](AlpacaCore/conformu/Gemini/Astro%20Focuser%20Pro/) |

<details>
<summary><strong>Gemini Focuser Driver Notes</strong></summary>

- **Protocol**: MyFocuserPro2 serial protocol (no SDK required)
- **Connection**: USB/Serial (CH340/CH341 adapter). Auto-detection supported.
- **Auto-detection**: Scans `/dev/serial/by-id/` for CH340/CH341 USB-serial devices and probes with firmware handshake. The scan also checks all numbered `ttyUSB` and `ttyACM` ports whose USB descriptors match.

</details>

### iOptron

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| iEAF Electronic Focuser | USB/Serial | ✓ | [ConformU Validation](AlpacaCore/conformu/iOptron/iEAF/) |
| iAFS2/3 Automatic Focuser (2" and 3" models) | USB/Serial | ✓ | [ConformU Validation](AlpacaCore/conformu/iOptron/iAFS2/) |
| iFR 3" Focuser-Rotator, focuser (2" and 4" not validated) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/iOptron/iFR%203%20Focuser/) |

<details>
<summary><strong>iOptron Focuser Driver Notes</strong></summary>

- **Protocol**: iEAF serial protocol (`:DeviceInfo#`, `:FI#`, `:FM`, `:FQ`, `:FZ`), no SDK required. The iAFS2/3 speaks the identical protocol and is served by the same driver; the web UI Model selector (iEAF / iAFS2/3) sets the reported device name. The `:DeviceInfo#` handshake accepts both model codes (2 = iEAF, 3 = iAFS2/3).
- **Connection**: USB/Serial via the built-in Prolific PL2303 bridge (iEAF 067b:23d3, or 067b:23a3 "ATEN Serial Bridge" on some units; iAFS2/3 067b:23a3); the model code from the handshake, not the USB ID, tells them apart, fixed 115200 baud. Auto-detection supported.
- **Auto-detection**: Scans `/dev/serial/by-id/` and raw serial ports for Prolific adapters and probes with the `:DeviceInfo#` handshake (a code naming another iOptron product is refused; an unlisted code connects under a generic name, unvalidated), which also distinguishes the iEAF from an iOptron mount on the same chip class.
- **Tested models**: iEAF (model code 2, firmware 100) and iAFS2 (model code 3) on Raspberry Pi, Linux arm64, ConformU 4.5.0: 0 errors, 0 issues, all members within timing targets for both
- **7.0 re-validation (iEAF)**: ConformU 4.6.0-rc.1 on 2026-12-19 against `stable/7.0` at d916e99 (7.0.0~beta3 version string), a second iEAF unit (model code 2, firmware 100, USB 067b:23a3) on a community Raspberry Pi 4: 0 errors, 0 warnings, 0 issues, all members within timing targets. Hardware checks on the same build: `Action("SetZero")` at step 1000 read 0 at once with IsMoving false, and a move to 500 then landed on 500; a USB pull read `Connected` false in the same 200 ms sample the tty vanished, Position then answered `NotConnected` ("link lost; Connect again once the focuser is back"), `Connected` stayed false after the replug until one Connect relinked with the position kept
- **7.0 re-validation (iAFS2/3)**: ConformU 4.6.0-rc.1 on 2026-12-19 against the same build, an iAFS (model code 3, firmware 100, USB 067b:23a3) on the same Raspberry Pi 4: 0 errors, 0 warnings, 0 issues, all members within timing targets. `SetZero` and the USB pull behaved as on the iEAF (position 0 at once, a later move landed; `Connected` false in the same 200 ms sample the tty vanished, one Connect relinked with the position kept, the replug having moved the tty from ttyUSB1 to ttyUSB0 under the same by-id path)
- **Not supported**: `StepSize` (hardware does not expose microns), temperature compensation
- **Protocol quirks**: `:FM`/`:FQ`/`:FZ` reply with a single `1` ack byte (no `#`), which the wrapper consumes so it cannot prefix the next `:FI#` frame. Status reads are served from a 100 ms cache so `DeviceState` costs one serial round trip.
- **`SetZero` action**: `Action("SetZero", "")` makes the current position 0 without moving the focuser (`:FZ#`); refused with `InvalidOperation` while the focuser is moving. ConformU does not test actions.
- **iFR focuser-rotator**: its own web UI vendor, "iOptron iFR", which adds a Focuser and a Rotator for the one unit; both share its single USB link (either Type-C port; plug in one). Model selector iFR 2"/3"/4" names the unit and sets `MaxStep` (62,500 steps of 0.4 um on the 2"/3", 65,000 on the 4"). `StepSize` 0.4 um and the internal temperature are reported; no temperature compensation. Handshake model code 05; see the Rotator section for the rotator half and `AlpacaCore/external/iOptron/iFR-protocol.md` for the protocol.
- **iFR tested model**: iFR 3" (model code 05, focuser and CAA firmware 260324), USB through VMware Fusion passthrough to a Debian 13 arm64 VM on Apple Silicon, ConformU 4.6.0-rc.1 run in the VM against localhost: 0 errors, 0 issues, 0 timing issues. Zeroed at the inner end of its travel first (the unit arrived reading outside the firmware's 0..99999 range, where every move is refused). The focuser report was replaced on 2026-11-04 by a run on a Raspberry Pi (Debian 13 arm64, the unit on the Pi's USB) with a linux-arm64 build of ConformU `main` (`4.6.0-rc.1+56718.f9ae65c`, the upstream publish flags): 0 errors, 0 issues, 0 timing issues, with the focuser range sweep and halt-while-moving that every ConformU release up to 4.6.0-rc.1 skips for a focuser without temperature compensation (ConformU `a226f298`; issue #2028, which made the five non-clamping focusers stop at the limit).

</details>

### OnStep

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| DIY OnStepX controller (CNC Shield V3, ESP32), focuser | USB/Serial, Wi-Fi | ✓ | [ConformU Validation](AlpacaCore/conformu/OnStep/DIY%20OnStepX%20CNC3%20ESP32%20Focuser/) |

<details>
<summary><strong>OnStep Focuser Driver Notes</strong></summary>

- **Driver**: the OnStep driver's Focuser (focuser 1-6 on an OnStepX controller), sharing the telescope's link. See the OnStep driver notes under Telescope Drivers.
- **Tested build (DIY OnStepX CNC3 ESP32)**: an ESP32 (WROOM-32E) on a CNC Shield V3, official OnStepX 10.30h with `PINMAP CNC3` (Config.h and pin-map settings only, no firmware code changes), TMC2209 drivers (standalone) on RA and Dec, TMC2208 drivers (standalone) on the focuser and the rotator, and two auxiliary features (an on/off switch and a PWM output). ConformU 4.6.0-rc.1 (build 56430) ran on a Raspberry Pi 5 (Linux arm64) against localhost, over USB (CH340, 9600 baud) and over Wi-Fi (the controller's command channel, port 9998) on 2026-12-30 with a build of `main` at `ec0d3a351` (#3923): 0 errors, 0 warnings, 0 issues and 0 timing violations on each. The 7.0 checks of #3494 ran on OnStepX 10.27m (10.30b's rotator came up park-failed on every boot, hjd1964/OnStepX#158, fixed in 10.30c) and `stable/7.0` at `55fe052de`, 2026-12-17: on both links the telescope, focuser, rotator and switch shared one link and each connected and disconnected on its own, and a member racing a Disconnect answered a value or NotConnected only. Focusers 2 to 6 were not tested (one focuser on the controller).

</details>

### PrimaLuceLab

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| ESATTO 2" | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/PrimaLuceLab/ESATTO%202/) |
| ESATTO 2" LP | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/PrimaLuceLab/ESATTO%202%20LP/) |
| SESTO SENSO 3 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/PrimaLuceLab/SESTO%20SENSO%203/) |
| SESTO SENSO 3 SC | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/PrimaLuceLab/SESTO%20SENSO%203%20SC/) |

<details>
<summary><strong>PrimaLuceLab Focuser Driver Notes</strong></summary>

- **Protocol**: PrimaLuceLab JSON serial protocol at 115200 8N1 over the unit's CP210x bridge (no SDK); summary in `AlpacaCore/external/PrimaLuceLab/ESATTO-ARCO-protocol.md`. ESATTO and SESTO SENSO 3 share the driver; one USB link per unit, shared with an ARCO plugged into it (see the Rotator section).
- **Capabilities**: absolute moves within the calibrated travel (`MaxStep` is the unit's calibrated maximum; a connect is refused on an uncalibrated unit), halt, temperature (external probe when plugged in, else the internal sensor). No temperature compensation; `StepSize` is not reported for the ESATTO 2" LP or the SESTO SENSO 3 (PrimaLuceLab publishes none for them).
- **Two-stage finish**: the ESATTO stops a few hundred steps short of the target, pauses under 0.2 s, then makes its final approach; the driver reads a stop short of the target as that pause for 1.5 s before it ends the move.
- **Tested models**: ESATTO 2" LP and ESATTO 2" (firmware 3.05.28, external temperature probe plugged in) on Linux arm64 (Raspberry Pi, Debian 13), ConformU 4.6.0-rc.1: 0 errors, 0 issues, 0 timing issues (DeviceState 81 ms and 80 ms against the 100 ms FAST target). 7.0 re-validation: ConformU 4.6.0 (build 56430) on Linux arm64 against AlpacaBridge 7.0.0-beta.2 (tag `v7.0.0-beta.2`, `dce3971d4`), 2026-12-12: 0 errors, 0 issues, 0 timing issues on the ESATTO 2" LP (issue #3484).
- **SESTO SENSO 3 and SESTO SENSO 3 SC**: identify themselves as `SESTOSENSO3` (firmware 1.0.9) and `SESTOSENSO3SC` (firmware 1.0.3, 1.0.9 since 2026-12-13) over the same CP2102N bridge as the ESATTO; each needs its 12 V supply plugged in (without it the SC refused its travel, and the connect says to plug it in). PrimaLuceLab publishes no step size for either, so `StepSize` is not implemented. Both validated on Linux arm64 (Raspberry Pi, Debian 13), ConformU 4.6.0-rc.1: 0 errors, 0 issues, 0 timing issues (DeviceState 87 ms each). 7.0 re-validation: ConformU 4.6.0 (build 56430) on Linux arm64 against AlpacaBridge 7.0.0-beta.2 (tag `v7.0.0-beta.2`, `dce3971d4`), 2026-12-12: 0 errors, 0 issues, 0 timing issues on the SESTO SENSO 3 (issue #3484). SESTO SENSO 3 SC, firmware 1.0.9: ConformU 4.6.0 against 7.0.0-beta.2 with the fixes for issues #3598, #3600, #3601 and #3620, 2026-12-13: 0 errors, 0 issues, 0 timing issues. Plain 7.0.0-beta.2 failed on #3600, and the first DeviceState took 0.10-0.135 s until #3620 (now 0.019 s).
- **Late replies**: a reply that names none of the values asked for (the late answer to a request already asked again) is skipped.
- **Lost and garbled replies**: the tested ESATTO 2" once answered a status read with the first 65 bytes missing and once left one unanswered during a move; a read whose reply is not JSON, or that has no reply within 400 ms, is asked once more. The same unit later stopped answering altogether until its 12 V was power-cycled.

</details>

### QHY

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| Q-Focuser (High Precision and standard) | USB/Serial | ✓ | [ConformU Validation](AlpacaCore/conformu/QHY/Q-Focuser/) |

<details>
<summary><strong>QHY Focuser Driver Notes</strong></summary>

- **Protocol**: Q-Focuser JSON serial protocol (`{"cmd_id":N,...}` / `{"idx":N,...}`), no SDK required. The QHY camera SDK is not involved; the driver only shares the `qhy` vendor group.
- **Connection**: USB CDC-ACM via the focuser's GigaDevice GD32 MCU (`28e9:018a`, `/dev/ttyACMn`), fixed 9600 baud. Auto-detection supported.
- **Auto-detection**: Scans `/dev/serial/by-id/` for the GigaDevice interface and checks raw serial ports by USB descriptor. The version handshake identifies the focuser.
- **Configuration**: `maxStep` (default 64000), `reverse`, `speed` (1 fastest to 8 slowest), `temperatureSource` (external probe or controller board), and the 12 V hold settings `holdForce`, `holdIhold` (0-16), `holdIrun` (0-30). `reverse` and `speed` are sent to the firmware at connect, and the hold settings too but only when the focuser reports a supply above 11.5 V. `maxStep` and `temperatureSource` are driver-side: `maxStep` bounds the ASCOM `Move` range (the firmware is not told a limit), and `temperatureSource` selects which sensor `Temperature` reports.
- **Tested model**: Q-Focuser High Precision (firmware 20231207, board 208) on Linux arm64. The committed report is from a linux-arm64 build of ConformU `main` (`4.6.0-rc.1+57921.bafca31`, the upstream publish flags) on the ZWO ASIAIR Plus (RK3568, OpenAstro mainline image) against localhost, 2026-12-12, on 7.0.0-beta.2 with #3474: 0 errors, 0 issues, 0 timing issues, including the range sweep and halt-while-moving that the released build skips; the released ConformU 4.6.0-rc.1 (build 56430) passed on the same build too. The external probe was attached (`Temperature` read 24 C and is in `DeviceState`). The unit moves about 760 to 820 steps/s (each 32000-step leg of the sweep took 39 s), so a full-range leg takes about 80 s, past ConformU's default 60 s `FocuserTimeout`: start a run with the focuser at 0, as this one did, or raise `FocuserTimeout` to 120 s (a run started at 63000 timed out on `Move - To 0` and every later move cascaded). It replaces the 2026-12-09 run of the released 4.6.0-rc.1 on the StellaVita (6.0.0-beta.8 with #3244), where `Halt` took 0.008 s; before #3244 it took 1.24 s (#2137 rig check, 2026-12-05). The earlier 4.5.1 report, made with the probe attached, proved one short move and Halt. The hardware checks passed: `Position` read cleanly for 45 s through the post-move telemetry silence (#2031), a reconnect 0.4 s after a move connected in 225-280 ms (#2041), and moves beyond MaxStep and below 0 stopped at 64000 and 0 (#2028). On 7.0.0-beta.2 with #3474 (#3474 test plan): six repeated Connects kept the firmware and the serial session (no handshake sent); a USB port disable dropped `Connected` at once, every member answered `NotConnected`, `DeviceState` was empty, the log held one ERROR and the poll ended in that tick; Disconnect cleared the lost-link latch and the next Connect relinked and moved.
- **Link loss**: if the USB cable is pulled mid-session, the next poll (within 250 ms) finds it: `Connected` reads false, every member throws `NotConnected`, the state poll stops, and the port is released so a replugged focuser re-enumerates under the same name. Set `Connected` true again to reconnect.
- **Not supported**: `StepSize` (hardware does not expose microns), temperature compensation
- **Protocol quirks**: no moving flag, so `IsMoving` is derived from position versus target with a 1.5 s stall grace; `Position`, `IsMoving` and `Temperature` are served from a 250 ms state poll with no serial round trip at read time. The firmware answers no temperature/voltage telemetry for about 10 s after a move, so telemetry is polled best effort (once a second while idle, backed off after a miss) and the last reading is kept; `Temperature` serves the last reading through a move and reports an error only once the focuser has been idle for 30 s without answering.
- **Temperature probe**: with nothing in the external probe socket the firmware reports a sentinel that floats between about -87 C and -111 C, which the driver refuses as `PropertyNotImplemented` ("No external temperature probe is plugged in..."); set `temperatureSource` to the controller board to read its sensor instead. A unit plugged into USB before its 12 V supply can stop taking USB data until it is replugged; the driver now refuses the connect instead of hanging: within about 3 s on an explicit port ("handshake failed after 3 attempts ... not taking data (USB endpoint stalled); unplug and replug it") and in about 1.6 s per candidate port on auto-detect ("No QHY Q-Focuser found on any serial port"; several GD32 ACM ports add up).

</details>

### ToupTek

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| AAF (Astro Auto Focuser) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ToupTek/AAF/) |

<details>
<summary><strong>ToupTek Focuser Driver Notes</strong></summary>

- **SDK**: ToupTek toupcamsdk 2026-05-19 (shared with the ToupTek camera driver)
- **Connection**: USB. Devices are enumerated via `Toupcam_EnumV2` and filtered by `TOUPCAM_FLAG_AUTOFOCUSER`.
- **Configuration**: `focuserIndex` (0-based among AAF devices) or `focuserId` (opaque SDK id; overrides index).
- **Capabilities**: Absolute positioning, halt, max-step query, on-board temperature (tenths of °C), backlash and reverse direction supported by the firmware. `StepSize` is not exposed because the AAF firmware does not report mechanically-valid microns-per-step for arbitrary focuser setups.
- **Temperature compensation**: Not implemented — the AAF action set does not expose a temp-comp control.
- **`SetZero` action**: `Action("SetZero", "")` makes the current position 0 without moving the focuser (`Toupcam_AAF(SETZERO)`); refused with `InvalidOperation` while the focuser is moving. ConformU does not test actions.
- **ConformU**: validated with ConformU 4.3.0 (0 errors, 0 issues on Linux arm64) and re-validated with ConformU 4.5.3 on SDK 60.31488.20260519 (ToupTek StellaVita, Raspberry Pi CM4, PR #1147, 2026-10-25: 0 errors, 0 issues, 0 timing issues). A linux-arm64 build of ConformU `main` (`4.6.0-rc.1+56718.f9ae65c`) on a Raspberry Pi, 2026-11-04, after issue #2028, ran the focuser range sweep and halt-while-moving on this focuser without temperature compensation: 0 errors, 0 issues, 0 timing issues. Its legs are at most half the range (12500 steps, about 39 s at the AAF's ~325 steps/s), inside ConformU's default 60 s `FocuserTimeout`; a full 25000-step move takes about 77 s. 4.6.0-rc.1 (build 56430) — re-validated at 6.0.0-beta.8 on the StellaVita and SDK 60.31488.20260519 (#2132, 2026-12-05): 0 errors, 0 issues, 0 timing issues; the report replaces the `main`-build run. The released build skips the range sweep on a focuser without temperature compensation, so the clamps are proven by the rig check below. Re-validated with 4.6.0-rc.1 (build 56430) at 7.0.0-beta.2 with the #3635 fix (6e91b80cd) on the ZWO AirPlus RK3568 (Debian 13 arm64), firmware 1.0.1.20240905, 2026-12-13 (#3471): 0 errors, 0 issues, 0 timing issues; that report replaces the StellaVita one.
- **7.0 rig check (#3471)**: ZWO AirPlus RK3568 (Debian 13 arm64), AAF firmware 1.0.1.20240905, SDK 60.31488.20260519, 2026-12-13. `Action("SetZero")` made the position 0 at once without a move. A cable pull found the SDK answering the AAF's reads with success and 0, so the focuser stayed `Connected` at Position 0 (#3635); with the fix the status fault latches at once and the focuser is lost 30 s later, a Disconnect clears the reason and the next Connect relinks ([ToupTek notes](.github/instructions/touptek.instructions.md)).
- **6.0 rig check (#2132)**: `Move(26000)` and `Move(-1000)` returned OK, the driver sent `SETPOSITION 25000` and `SETPOSITION 0` to the AAF, and the focuser stopped at both limits (#2028). During a 37 s move, nine clients made 3,336 `IsMoving`, `Position` and `Temperature` requests and the AAF saw 286 status refills, each one burst of `ISMOVING`, `GETPOSITION` and `GETTEMP`, at least 114 ms apart (#294).

</details>

### ZWO

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| EAF | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/EAF/) |
| EAFN (EAF Robotic Focuser, SKU ZWO-EAFN) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/EAFN/) |

<details>
<summary><strong>ZWO Focuser Driver Notes</strong></summary>

- **SDK**: ZWO EAF Focuser SDK Version 1.8.5 (build target)
- **EAFN validation**: the committed report is a ConformU 4.6.0-rc.1 (build 56430) run on Linux arm64 (Raspberry Pi 5, over localhost) with EAF SDK 1.8.5, 2026-12-15, on a test build of branch `deps/zwo-sdks-onstep-ref` at `4086531d2` (issue #3663): 0 errors, 0 issues, all members within timing targets. A run on AlpacaBridge 7.0.0-beta.5 (2026-12-24, tag `v7.0.0-beta.5`, `f2b060370`) with EAF SDK 1.8.1 was also 0 errors, 0 issues, all members within timing targets; its report is on `stable/7.0`.
- **Connection**: USB (requires libusb-1.0)
- **EAF Pro Bluetooth**: The ZWO EAF Pro Bluetooth version will only currently work with USB connection. Bluetooth support is not yet implemented.
- **EAF and EAFN**: the EAFN (EAF Robotic Focuser, SKU ZWO-EAFN) is served by the same driver with the same configuration as the EAF; there is no model selector. `Name` is `ZWO ` plus the model `EAFGetType()` reads at connect (`ZWO EAFN` on the rig's EAFN, whose `EAF_INFO` name reads `EAF`), falling back to the `EAF_INFO` name (decision 0024).
- **EAF ConformU run needs `FocuserTimeout` above its default 60 s**: the EAF moves about 260 steps/s, so the range sweep's leg to 0 or to MaxStep (60000 steps, about 4 min) overruns ConformU's default and cascades into dozens of "already moving" Issues; the committed report (a linux-arm64 build of ConformU `main`, `4.6.0-rc.1+56718.f9ae65c`, on a Raspberry Pi, 2026-11-04, after issue #2028; the first ConformU build that runs the focuser range sweep on a focuser without temperature compensation) used `FocuserTimeout` 360 s in `conform.settings`: 0 errors, 0 issues, 0 timing issues.
- **Max Step**: the EAF stops a move at the max step stored in the unit and does so silently, and `MaxStep` reports that stored value. The optional `maxStep` setting (1 to the unit's own step range; blank = leave the stored value alone) is written to the unit at connect with `EAFSetMaxStep` when it differs from the stored one, and `MaxStep` then reports it. A value above the unit's step range is clamped to it, with a warning in the log. A unit that stores max step 0 with no `maxStep` set still connects, as before the setting existed: `MaxStep` reads 0 and each `Move` is refused until Max Step is set.
- **`SetZero` action**: `Action("SetZero", "")` makes the current position 0 without moving the focuser (`EAFResetPostion`); refused with `InvalidOperation` while the focuser is moving. ConformU does not test actions.

</details>

[↑ Back to top](#alpacabridge-supported-drivers)

## ObservingConditions Drivers

The Remote Alpaca vendor (`remotealpaca`, issue #1753) serves the ObservingConditions, SafetyMonitor, Rotator, FilterWheel, Switch, Telescope, Focuser, CoverCalibrator, Dome and Camera devices of another Alpaca server through this one (a SafetyMonitor reads unsafe once the link to the other one is lost; see SafetyMonitor Drivers). It has no hardware evidence: unit tests against a scripted upstream, a fake ConformU run per device type (`AlpacaCore/conformu/Remote Alpaca/Fake/`), and ConformU 4.6.0-rc.1 runs against the ASCOM Alpaca Simulators 0.4.0 through this server on the Raspberry Pi 5 rig on the 7.0 code (`stable/7.0` 044689d86, 2026-12-15). All ten device types pass with no errors, warnings, issues or timing misses, one report each in `AlpacaCore/conformu/Remote Alpaca/OmniSim/`. The Telescope report has its site, site-derived and clock values redacted. Its extended rate-offset tests, which read the rate 12-16 % short at the default 2 s poll on 2026-11-30 (#2923), are within 2.5 % since #2946. The Switch run needed one simulator setting changed (see Switch Drivers). A simulator is not hardware, so it has no row here yet.

### Open-Meteo

| Source | Connection | Linux<br>(arm64) | Status |
|--------|------------|------------------|--------|
| Open-Meteo Forecast API | HTTPS | ✓ | [ConformU Validation](AlpacaCore/conformu/OpenMeteo/) |

<details>
<summary><strong>Open-Meteo ObservingConditions Driver Notes</strong></summary>

- **Source**: the `current` values of Open-Meteo's free forecast API (`api.open-meteo.com/v1/forecast`) for a configured site: temperature, humidity, dew point, ground-level pressure, wind speed, direction and gust, cloud cover and rain rate. They come from weather models, not from a sensor at the site. The data is by [Open-Meteo.com](https://open-meteo.com/), CC BY 4.0; the free API is for non-commercial use.
- **Configuration**: `latitude` and `longitude`, optional poll interval (default 600 s) and timeout. No account and no key.
- **Age of the data**: the model values change every 15 minutes, and `TimeSinceLastUpdate` counts from the time they are for. In a 33 minute check on the rig the age stayed below about 17 minutes.
- **Not served**: SkyBrightness, SkyQuality, SkyTemperature and StarFWHM.
- **ConformU**: ConformU 4.6.0 (build 56430) on the ZWO AirPlus RK3568 (Debian 13 trixie arm64) over localhost, 2026-12-30, on a fork build of 7.0.0 with this driver: 0 errors, 0 issues, 0 timing issues, against the live service. The site coordinates are redacted in the report.
- **Fake ConformU run**: a fake report over a scripted reply (`AlpacaCore/conformu/OpenMeteo/Fake/`) is fake evidence only; the table row rests on the report against the live service.

</details>

### OpenWeather

| Source | Connection | Linux<br>(arm64) | Status |
|--------|------------|------------------|--------|
| OpenWeather Current Weather API | HTTPS | ✓ | [ConformU Validation](AlpacaCore/conformu/OpenWeather/) |

<details>
<summary><strong>OpenWeather ObservingConditions Driver Notes</strong></summary>

- **Source**: OpenWeather's Current Weather API (`api.openweathermap.org/data/2.5/weather`) for a configured site: temperature, humidity, ground-level pressure (`main.grnd_level`, not the sea-level value), wind speed, direction and gust, the model's cloud cover and the rate of rain and snow. DewPoint is computed from temperature and humidity.
- **Configuration**: `apiKey` (required; a free key from openweathermap.org), `latitude`, `longitude`, optional `pollIntervalSeconds` (120-3600 s, default 600; the free plan allows 1000 calls a day) and `timeoutMs` (1-60000 ms).
- **The API key** is kept in `config/secrets.json` (mode 0600), never in `registered_devices.json`, and no response returns it. The web form shows it as set or not set; leave the box empty to keep it. Removing the device deletes the key; moving it to another number needs the key entered again. Any host on the LAN can still replace it, since Alpaca has no login (decision 0007).
- **Not served**: SkyBrightness, SkyQuality, SkyTemperature and StarFWHM. A value OpenWeather leaves out (a gust on a calm day) reads `ValueNotSet`; a sensor is supported from its first value.
- **Fake ConformU run**: a fake report over a scripted reply (`AlpacaCore/conformu/OpenWeather/Fake/`) is fake evidence only; the table row rests on the report against the live service.
- **7.0 re-validation**: ConformU 4.6.0 (build 56430) on Linux arm64 against AlpacaBridge 7.0.0-beta.2 (tag `v7.0.0-beta.2`, `dce3971d4`), 2026-12-12: 0 errors, 0 issues, 0 timing issues against the live service (issue #3492; site coordinates redacted in the report).

</details>

### PrimaLuceLab

| Model | Connection | Linux<br>(arm64) | Status |
|-------|------------|------------------|--------|
| ECCO2 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/PrimaLuceLab/ECCO2/) |

<details>
<summary><strong>PrimaLuceLab ECCO2 ObservingConditions Driver Notes</strong></summary>

- **Connection**: the ECCO2's own USB port (FTDI FT-X, 9600 8N1), not the focuser's. Auto-detect probes FTDI and PrimaLuceLab-named ports with the module's read command; `primaluceIndex` counts ECCO modules only.
- **Sensors**: Temperature, Humidity, Pressure (station pressure, not reduced to sea level) and DewPoint (computed from the first two). The rest answer `PropertyNotImplemented`. `AveragePeriod` is 0 only.
- **Probes**: the Action `eccoprobes` returns the temperatures and states (ok, missing, uncalibrated) of the three probe ports, 5 to 7. AlpacaBridge only reads the module: calibrate the probes and set the LED in PrimaLuceLab's software.
- **Read spacing**: the module reads its temperature 1.23 °C low for each read sent within about 1 s of the last one, so the driver keeps reads at least 1.5 s apart: a Refresh or a poll sooner than that serves the last reading.
- **ConformU**: 4.6.0-rc.1 (build 56430) on a Raspberry Pi (Debian 13, arm64) over localhost, 2026-12-07, an ECCO2 with firmware 2.0 and three probes: 0 errors, 0 issues, 0 timing issues (interface version 2; DeviceState 20 ms). 7.0 re-validation: ConformU 4.6.0 (build 56430) on Linux arm64 against AlpacaBridge 7.0.0-beta.2 (tag `v7.0.0-beta.2`, `dce3971d4`), 2026-12-12: 0 errors, 0 issues, 0 timing issues (issue #3487).
- **Protocol**: `AlpacaCore/external/PrimaLuceLab/ECCO-protocol.md`.

</details>

### WeeWX

| Source | Connection | Linux<br>(arm64) | Status |
|--------|------------|------------------|--------|
| WeeWX HTTP JSON | HTTP(S) | ✓ | [ConformU Validation](AlpacaCore/conformu/WeeWX/) |

<details>
<summary><strong>WeeWX ObservingConditions Driver Notes</strong></summary>

- **Source**: WeeWX HTTP JSON feed (`lcd_datasheet.current`). A sensor the feed has never carried answers `PropertyNotImplemented`, as do CloudCover, RainRate, SkyBrightness, StarFWHM, WindDirection and WindGust, which the driver never maps; one that has reported and then has no value answers `ValueNotSet`.
- **Units**: each sensor's `units` label in the feed decides the conversion (US, metric and metric-wx). A temperature, wind speed or pressure with no label, or one the driver does not know, answers `DriverException`; the other sensors keep answering (issue #3916).
- **Pressure**: the feed's station `pressure`. The sea-level `barometer` is not served, so a feed with only that one has no Pressure.
- **Connection**: HTTP(S) to WeeWX REST/JSON endpoint.
- **Configuration**: `weewxUrl` (required), optional `pollIntervalSeconds`, `timeoutMs` (1-60000 ms). A response body over 1 MiB fails the fetch.
- **ConformU**: 4.6.0-rc.1 (build 56430) on the ZWO AirPlus (RK3568) over localhost against a build of `stable/7.0` at `7520ba383` plus the #3483 parser fix, 2026-12-16, reading a public WeeWX station over https: 0 errors, 0 issues, 0 timing issues (interface version 2). That feed carries temperature, humidity, dew point, pressure and wind speed; the other sensors answer not implemented. It has no `dateTime` or `generation_time`, so `TimeSinceLastUpdate` counts from the last fetch.
- **6.0 rig check (#2144)**: while disconnected `TimeSinceLastUpdate` answers `NotConnected` (#1016). The https URL connects; the station only serves https (its http address redirects there), so a plain-http feed was not tried on hardware. Refusing other schemes and the 1 MiB cap (#1718) are covered by the fake tests in `test_weewx_observingconditions.cpp` and `test_catalog_builtins.cpp`.
- **7.0 rig check (#3483)**: the rig polled a LAN copy of that feed every 10 s, and the copy's server was then stopped. The third failed poll latched the fault (sensor reads answer `DriverException` "communications compromised", `Connected` stays true); 30 s later `Connected` read false, every member answered `NotConnected` and the poll stopped; one Connect relinked once the server answered. A `dateTime` 10 minutes old read an age of 600 s; one an hour ahead, or past `system_clock` (9.5e9), read the fetch time. The check found that a bare `dateTime` placed before the sensors was read as the next sensor's value (an age of about 57 years), fixed in the same pull request.
- **Fake ConformU run**: a fake report over a scripted feed (`AlpacaCore/conformu/WeeWX/Fake/`) is fake evidence only; the table row rests on the hardware report.

</details>

[↑ Back to top](#alpacabridge-supported-drivers)

## Rotator Drivers

**Reverse and `MechanicalPosition`**: with Reverse on, the ZWO CAA and the iOptron iFR report the physical angle as `MechanicalPosition`, so before a Sync it differs from `Position` (30 against 330 degrees). The WandererAstro, PrimaLuceLab ARCO and OnStep rotators report the mirrored angle, so before a Sync the two are equal. `MoveMechanical` uses the same angle as `MechanicalPosition`. A Remote Alpaca rotator does what the other server does.

The Remote Alpaca vendor (`remotealpaca`, issue #1753) serves the Rotator device of another Alpaca server through this one. `IsMoving`, `Position` and `MechanicalPosition` are the values of the last poll of the other server; a move reads `IsMoving` true at once, and `Halt` is sent even while the polls fail. ConformU 4.6.0-rc.1 passes it with no errors, warnings or issues against the ASCOM Alpaca Simulators 0.4.0 through this server on the Raspberry Pi 5 rig on the 7.0 code (`stable/7.0` 044689d86, 2026-12-15, `AlpacaCore/conformu/Remote Alpaca/OmniSim/OmniSim-rotator-Linux-arm64.txt`); a run on 2026-11-30 was also clean; a simulator is not hardware, so it has no row here yet.

### iOptron

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| iFR 3" Focuser-Rotator, rotator (2" and 4" not validated) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/iOptron/iFR%203%20Rotator/) |

<details>
<summary><strong>iOptron Rotator Driver Notes</strong></summary>

- **Protocol**: iFR CAA serial commands (`:RI#`, `:RM`, `:RQ#`, `:RY`, `:RR0#`/`:RR1#`), no SDK. Protocol summary and sources (rig captures, INDI `iafscaa.cpp`, iOptron Commander 10.0.2): `AlpacaCore/external/iOptron/iFR-protocol.md`.
- **Connection**: USB via the unit's Prolific bridge (067b:23a3), fixed 115200 baud, shared with the iFR focuser: add the unit as both an iFR Focuser and an iFR Rotator under the "iOptron iFR" vendor; either can connect first. Auto-detection supported (handshake model code 05).
- **Capabilities**: absolute, relative and mechanical moves, Halt, hardware Reverse, IRotatorV4 Sync stored in the unit (survives a power cycle). StepSize 0.004 deg.
- **Moves never cross 0/360**: the firmware turns the long way rather than through 0 (360 deg in about 82 s at 4.4 deg/s), so a client's move timeout must allow about 90 s. The ConformU runs here used `RotatorTimeout` 120 s; at the 60 s default, `MoveAbsolute 405` (315 to 45 deg, the long way) times out at 61 s.
- **Tested model**: iFR 3" (model code 05, CAA firmware 260324), USB through VMware Fusion passthrough to a Debian 13 arm64 VM on Apple Silicon, ConformU 4.6.0-rc.1 run in the VM against localhost: 0 errors, 0 issues, 0 timing issues.

</details>

### OnStep

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| DIY OnStepX controller (CNC Shield V3, ESP32), rotator | USB/Serial, Wi-Fi | ✓ | [ConformU Validation](AlpacaCore/conformu/OnStep/DIY%20OnStepX%20CNC3%20ESP32%20Rotator/) |

<details>
<summary><strong>OnStep Rotator Driver Notes</strong></summary>

- **Driver**: the OnStep driver's Rotator (an OnStepX controller's rotator axis), sharing the telescope's link. See the OnStep driver notes under Telescope Drivers.
- **Tested build (DIY OnStepX CNC3 ESP32)**: an ESP32 (WROOM-32E) on a CNC Shield V3, official OnStepX 10.30h with `PINMAP CNC3` (Config.h and pin-map settings only, no firmware code changes), TMC2209 drivers (standalone) on RA and Dec, TMC2208 drivers (standalone) on the focuser and the rotator, and two auxiliary features (an on/off switch and a PWM output). ConformU 4.6.0-rc.1 (build 56430) ran on a Raspberry Pi 5 (Linux arm64) against localhost, over USB (CH340, 9600 baud) and over Wi-Fi (the controller's command channel, port 9998) on 2026-12-30 with a build of `main` at `ec0d3a351` (#3923): 0 errors, 0 warnings, 0 issues and 0 timing violations on each. The 7.0 checks of #3494 ran on OnStepX 10.27m (10.30b's rotator came up park-failed on every boot, hjd1964/OnStepX#158, fixed in 10.30c) and `stable/7.0` at `55fe052de`, 2026-12-17: on both links the telescope, focuser, rotator and switch shared one link and each connected and disconnected on its own, and a member racing a Disconnect answered a value or NotConnected only. Focusers 2 to 6 were not tested (one focuser on the controller).

</details>

### Pegasus Astro

| Model | Connection | Linux<br>(arm64) | Status |
|-------|------------|------------------|--------|
| Falcon Rotator v2 (M68) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/PegasusAstro/Falcon%20Rotator%20v2/) |

<details>
<summary><strong>Pegasus Astro Falcon Rotator v2 Driver Notes</strong></summary>

- **Connection**: the rotator's own USB port, with auto-detect by its USB name. Wi-Fi is not used. The first Falcon Rotator speaks another protocol and is refused.
- **Capabilities**: absolute, relative and mechanical moves, Halt, Reverse and IRotatorV4 Sync. Reverse and Sync are done in the driver. StepSize is 0.01 degrees.
- **Direction**: the unit counts its angle clockwise, seen from the camera side, and ASCOM counts counterclockwise. `MechanicalPosition` is 360 minus the unit's angle, so it differs from the angle Pegasus Astro's software shows. Checked by eye on the tested unit.
- **Cable limit**: the driver reads the unit's 220 degree cable limit and never changes it. With the limit on, a move can go the long way round. The tested unit turns at about 2.2 degrees/s, and its longest ConformU move took about 122 s, so ConformU's default 60 s rotator timeout is too short (`RotatorTimeout`; this run used 300 s).
- **ConformU**: ConformU 4.6.0 (build 56430) on the ZWO AirPlus RK3568 (Debian 13 trixie arm64) over localhost, 2026-12-30, on a fork build of 7.0.0 with this driver: 0 errors, 0 issues, 0 timing issues. Firmware 2.1, connected by auto-detect, cable limit on.
- **Protocol**: `AlpacaCore/external/PegasusAstro/FalconRotator2-protocol.md`.

</details>

### PrimaLuceLab

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| ARCO 2 | USB (via ESATTO / SESTO SENSO 3) | ✓ | [ConformU Validation](AlpacaCore/conformu/PrimaLuceLab/ARCO%202/) |

<details>
<summary><strong>PrimaLuceLab Rotator Driver Notes</strong></summary>

- **Connection**: the ARCO has no USB port of its own; it plugs into an ESATTO or SESTO SENSO 3 and shares that unit's USB link with the focuser. A connect is refused while the host unit reports its ARCO port disabled.
- **Capabilities**: absolute/relative/mechanical moves, halt, Reverse and IRotatorV4 Sync done in the driver (the ARCO's own frame is never moved). The ARCO turns within -180..+180 degrees, so a move across 180 degrees goes the long way round.
- **Speed**: about 1.3 degrees/s on the tested unit, so a 90 degree move takes about 70 s and a move across 180 degrees up to about 270 s. ConformU's default 60 s rotator timeout (`RotatorTimeout` in `conform.settings`) is too short; the validation run used 300 s.
- **Tested model**: ARCO 2 on an ESATTO 2" LP, Linux arm64 (Raspberry Pi, Debian 13), ConformU 4.6.0-rc.1 with `RotatorTimeout` 300: 0 errors, 0 issues, 0 timing issues. 7.0 re-validation: ConformU 4.6.0 (build 56430) on Linux arm64 against AlpacaBridge 7.0.0-beta.2 with the fixes for issues #3598 and #3600 (#3606, #3607), 2026-12-13: 0 errors, 0 issues, 0 timing issues (issue #3484). Plain 7.0.0-beta.2 gave 7 issues there (#3598).

</details>

### ZWO

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| CAA | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/CAA/) |

<details>
<summary><strong>ZWO Rotator Driver Notes</strong></summary>

- **SDK**: ZWO CAA SDK Version 1.6.1 (build target)
- **Connection**: USB (requires libusb-1.0)
- **ConformU**: validated with ConformU 4.2.1, and with ConformU 4.6.0-rc.1 (build 56430) on the ToupTek StellaVita (Raspberry Pi CM4) over localhost against the `v6.0.0-beta.8` release `.deb`, 2026-12-05: 0 errors, 0 issues, 0 timing issues. The committed report is the 7.0 run below.
- **6.0 cross-cutting check (#2145)**: while disconnected every operational member answers `NotConnected` and `DeviceState` is an empty list (#1478). With the USB cable pulled, the driver saw the removal 25 ms after the kernel and `Connected` went false at once, with `Position` answering "was removed from USB; Connect again"; after the replug one Connect reopened it in 2.1 s at the same angle (decision 0009, #1723).
- **7.0 validation (#3475)**: ConformU 4.6.0-rc.1 (build 56430) on the ZWO AirPlus RK3568 (Debian 13 trixie arm64) over localhost, CAA firmware 1.1.1, SDK 1.5.9.0, 2026-12-13, against the #3643 fix build on `stable/7.0` (`94e43b744` plus the Player One wheel changes and the #3644 `--exclude-libs` that keeps the CAA archive's bundled hidapi private; the CAA driver is as at `94e43b744`): 0 errors, 0 issues, 0 timing issues; the committed report is this run. With the USB cable pulled, the next status read failed with `CAA_ERROR_REMOVED` 87 ms after the kernel logged the disconnect: `Connected` false, `Position` "ZWO CAA <serial> was removed from USB; Connect again when it is back", `DeviceState` empty, one WARN with the last angle. After the replug one Connect, with no Disconnect first, reopened it in 2.0 s at the same angle, and a 5° move landed. Four Connects left the angle unchanged with `IsMoving` false, so opening a CAA does not move it.

</details>

### WandererAstro

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| WandererRotator Mini (V1 / V2) | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/WandererAstro/WandererRotator%20Mini%20V2/) |
| WandererRotator Lite V2 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/WandererAstro/WandererRotator%20Lite%20V2/) |

<details>
<summary><strong>WandererAstro Rotator Driver Notes</strong></summary>

- **Protocol**: WandererRotator ASCII serial protocol, firmware ≥ 20240226 required (no SDK; protocol reference: INDI `wanderer_rotator_mini`). No published docs — V2 firmware report formats verified against real hardware.
- **Connection**: USB (CH340 adapter, fixed **19200 baud, 8N1**). The motor needs the separate DC power input; the serial link works without it, but moves silently do nothing.
- **Auto-detection**: Scans `/dev/serial/by-id/` for CH340/CH341 USB-serial devices (vendor `1a86`) and probes each with the rotator identity handshake. The scan also checks all numbered `ttyUSB` and `ttyACM` ports whose USB descriptors match.
- **Capabilities**: absolute/relative/mechanical moves, halt, Reverse, IRotatorV4 Sync. Reverse and the Sync offset are applied by the driver and kept across restarts. StepSize is 1/1142° on the Mini and 1/1199° on the Lite V2. The first Lite and the Pro connect, but their moves are refused.
- **Tested models**: WandererRotator Mini V2 (firmware 20250222) and WandererRotator Lite V2 (firmware 20261025) on Linux arm64 (Debian 13).
- **Lite V2 ConformU**: ConformU 4.6.0 (build 56430) on the ZWO AirPlus RK3568 (Debian 13 trixie arm64) over localhost, connected by auto-detect, `RotatorTimeout` 300 s, 2026-12-30, on a fork build of 7.0.0 with this driver: 0 errors, 0 issues, 0 timing issues. The longest move took about 65 s.
- **Running ConformU**: set ConformU's rotator timeout to 120 s (the default is 60 s). The driver keeps the cables from winding up, so one of ConformU's moves turns 270 degrees the other way round, which takes about 65 s.
- **ConformU**: validated with ConformU 4.4.0. A 6.0 run with ConformU 4.6.0-rc.1 (build 56430) on the ToupTek StellaVita (Raspberry Pi CM4) over localhost against the `v6.0.0-beta.8` release `.deb`, 2026-12-05, was also 0 errors, 0 issues, 0 timing issues. Re-validated at 7.0 with ConformU 4.6.0-rc.1 (build 56430) on the ZWO AirPlus RK3568 (Debian 13 trixie arm64) over localhost, on a `stable/7.0` build at `94e43b744` (the rotator driver as at that commit), connected by auto-detect, 2026-12-13 (#3476): 0 errors, 0 issues, 0 timing issues; this is the committed report.
- **6.0 rig check (#2143)**: no angle reads exactly 360 (#1756): sub-step moves either side of 0, `MoveAbsolute(359.9999)`, `MoveMechanical(359.99999)` and a sync to 359.99999 left `Position`, `MechanicalPosition` and `TargetPosition` in [0, 360). The connected link holds the port exclusively, so another program's `stty` is refused ("Device or resource busy"); after a root retune to 9600 baud, `VMIN=1`, `VTIME=0`, the move ended with the no-completion-report fault after 8.1 s and Disconnect returned in 0.01 s (#1202), and one Connect restored the port settings.
- **A pulled USB cable on 6.0 is not a lost link**: pulled mid-move, the driver reported the no-completion-report fault ("check the DC power supply") about 4.6 s later and `Connected` stayed true; the next move failed with `Serial write failed: Input/output error`. Disconnect and Connect recover it (auto-detect finds the new port node). `main` drops `Connected` at once (#1989, #2249).
- **7.0 rig check (#3476)**: a USB cable pulled mid-move is a lost link at once: the driver logged `link lost on /dev/ttyUSB0: Serial link lost (errno 5) (port released)` 1 ms after the kernel's disconnect, `Connected` read false and `IsMoving` `NotConnected` "WandererRotator link lost; Connect again once the rotator is back". Pulled with nothing moving, `Connected` still read true 10 s later, as documented (the rotator sends nothing between moves); the next Move was refused with `NotConnected` "WandererRotator Serial link lost (errno 5)" and `Connected` read false from then on. Connect after each replug relinked (6.6 s and 5.4 s, including the CH340 boot retry), cleared the reason, and a move landed. A second auto-detect rotator, connected while the first held `/dev/ttyUSB0`, logged `WandererRotator scan kept /dev/ttyUSB0 in the auto-detect index without probing: a connected WandererRotator holds it` at DEBUG and was refused with "Serial port /dev/ttyUSB0 is already in use by the connected WandererRotator". Not run: the non-CH340 skip line (#2212, no second adapter) and the `NP`/`LIMIT` refusal (needs firmware 20261025; this unit runs 20250222).
- **Cable travel, firmware 20261025 and later**: the unit itself only turns from 0 to 360 degrees of its own zero and refuses anything else, so the driver stays inside that. Every angle can be reached, but a small move across the zero goes the long way round (a full turn, up to about 90 s). Checked on a Lite V2.
- **Cable travel, older firmware**: the driver keeps the rotator within 185 degrees of the unit's own zero, either way, so the cables cannot wind up. Every angle can be reached, but a move near the end of that range can go the long way round (up to a full turn, about 86 s). Route the cables so they hang free at the unit's zero. A unit already wound further than that when it connects draws a warning in the log, and the next moves turn it back.

</details>

[↑ Back to top](#alpacabridge-supported-drivers)

## SafetyMonitor Drivers

The Remote Alpaca vendor (`remotealpaca`, issue #1753) serves the SafetyMonitor device of another Alpaca server through this one. `IsSafe` reads `false` once the link is lost: at once when the other server refuses the connection, otherwise after `max(30 s, 3 x poll period)` with no answer. Before that it serves the last answer, which can be `true`, and once three polls in a row have failed it reports an error instead. ConformU 4.6.0-rc.1 passes it with no errors, warnings or issues against the ASCOM Alpaca Simulators 0.4.0 through this server on the Raspberry Pi 5 rig on the 7.0 code (`stable/7.0` 044689d86, 2026-12-15, `AlpacaCore/conformu/Remote Alpaca/OmniSim/OmniSim-safetymonitor-Linux-arm64.txt`); a run on 2026-11-30 was also clean; a simulator is not hardware, so it has no row here yet.

The Jackery vendor (`jackery`, issue #3345) reads a Jackery Explorer 1000 v2 power station over Bluetooth LE through BlueZ (decision 0028). Its SafetyMonitor reads unsafe below a battery charge threshold (20 % by default) and safe again a few points higher (25 % by default); the first reading after Connect needs the higher mark, so it fails closed. `IsSafe` reads `false` once the Bluetooth link is lost, and nothing reconnects until the client connects again. The SafetyMonitor and the Switch of one unit share one Bluetooth session, so give both the same serial. On a Raspberry Pi, unblock Bluetooth once as root (`sudo rfkill unblock bluetooth`); a Pi 4 running the Wi-Fi hotspot may fail to connect, and a USB Bluetooth adapter helps. The same goes for the StellaVita's on-board Bluetooth in the field: outdoors, with its hotspot in use and many Wi-Fi networks nearby, it did not hear a unit one foot away while a laptop beside it did. Use a USB Bluetooth adapter for field use.

### Jackery

| Device Type | Model Series | Connection | Linux<br>(arm64) | Status |
|-------------|--------------|------------|------------------|--------|
| Power station (battery charge threshold) | Explorer 1000 v2 | Bluetooth LE (BlueZ) | ✓ | [ConformU Validation](AlpacaCore/conformu/Jackery/Explorer%201000%20v2%20Safety%20Monitor/) |

<details>
<summary><strong>Jackery SafetyMonitor Driver Notes</strong></summary>

- **Explorer 1000 v2** (Model JE-1000D; `vendor: jackery`, `deviceType: safetymonitor`) — reads unsafe below `unsafeBelowPercent` (20 % by default) and safe again at that plus `hysteresisPercent` (5 by default). Read-only: the only frame ever written to the unit is its status query.
  - **Protocol**: the unit's own Bluetooth LE protocol (no SDK, no cloud account, no app pairing); the session key comes from the unit's own advertisement. See `.github/instructions/jackery.instructions.md` and decision 0028.
  - **Connection**: Bluetooth LE through BlueZ on the system D-Bus, found by its 15-character serial. A cold connect takes 15 to 60 s (14 to 45 low-level attempts on the rig), so connect it before a client that waits only 5 s on a synchronous `Connected=true`; ConformU's client is one (a cold run stops at "Alpaca client timeout after: 5 seconds"). Clients using `Connect()` and `Connecting`, and Ara, are not affected.
  - **Tested model**: Explorer 1000 v2 (JE-1000D) on the StellaVita (Raspberry Pi CM4, Debian 13 trixie arm64, BlueZ 5.82, on-board radio with the Wi-Fi hotspot on). With nothing drawing power the unit switches itself off about 10 minutes after it wakes; the link is then lost and `IsSafe` reads `false` until a client connects again.
  - **ConformU** 4.6.0-rc.1 (build 56430) — 0 errors / 0 issues / 0 timing, 2026-12-20, AlpacaBridge built from `stable/7.0` commit `3c12b7148` (package 7.0.0~beta3), ConformU on the ZWO ASIAIR Plus (Raspberry Pi CM4, Debian 13 trixie, BlueZ 5.82, on-board radio) over localhost. [Report](AlpacaCore/conformu/Jackery/Explorer%201000%20v2%20Safety%20Monitor/Linux-arm64.txt). It also passed ConformU 4.6.0-rc.1 (0 errors / 0 issues / 0 timing) on the RK3568 ASIAIR Plus (stock 4.19 kernel, BlueZ 5.82, on-board radio) the same day, connecting in 3 s; that report is not committed.

</details>

[↑ Back to top](#alpacabridge-supported-drivers)

## Switch Drivers

The Remote Alpaca vendor (`remotealpaca`, issue #1753) serves the Switch device of another Alpaca server through this one. The number of switches and each switch's name, range and `CanWrite` are read once at Connect; the values are those of the last poll of the other server, and a write reads back at once. ConformU 4.6.0-rc.1 passes it with no errors, warnings, issues or timing misses against the ASCOM Alpaca Simulators 0.4.0 through this server on the Raspberry Pi 5 rig on the 7.0 code (`stable/7.0` 044689d86, 2026-12-15, `AlpacaCore/conformu/Remote Alpaca/OmniSim/OmniSim-switch-Linux-arm64.txt`), with the simulators' switch 0 set to a 0 s change time. At its default of 3 s, `SetSwitch` and `SetSwitchValue` on that switch each take 3 s and miss ConformU's 1 s target, also straight against the simulators. To repeat the run, set `Duration Switch0` to 0 and add `NumSwitches` = 10 in the simulators' switch profile: without `NumSwitches` they ignore the saved switches and load their defaults. A simulator is not hardware, so it has no row here yet.

The Jackery vendor (`jackery`, issue #3345) serves six read-only gauges of a Jackery Explorer 1000 v2 power station over Bluetooth LE: battery %, input and output watts, battery temperature, and hours to empty and to full (99.9 when not discharging or not charging). Every write is refused. It shares the unit's one Bluetooth session with the Jackery SafetyMonitor (see SafetyMonitor Drivers).

### Celestron

| Device Type | Model Series | Connection | Linux<br>(arm64) | Status |
|-------------|--------------|------------|------------------|--------|
| Dew Heater | Smart DewHeater Controller 2x | USB (CDC-ACM) | ✓ | [ConformU Validation](AlpacaCore/conformu/Celestron/Smart%20DewHeater%20Controller%202x/) |

<details>
<summary><strong>Celestron Switch Driver Notes</strong></summary>

- **Smart DewHeater Controller 2x** (item 94035; `vendor: celestron`, `deviceType: switch`) — two dew heater outputs as 20 fixed Alpaca switches. Per heater: Power 0–100 % (sets Manual), Aggression 0–10 (sets Auto), Mode (read-only), Output W and Ring Temperature °C (an error without a thermistor). Then the 12V Output, ambient temperature, humidity and dew point (an error without the ambient sensor), and input voltage and current. Aggression 0 also sends Manual 0, because Auto 0 keeps heating. Opt-in **dew-point regulation** (ids 16-19, per heater a Regulate switch and a Dew Margin 0-10 °C): Regulate on captures the heater's setting, then the driver drives Manual power from the 2 s poll (PI, deadband ±0.5 °C) to hold the ring Dew Margin above the dew point; the X2's own Auto mode drew about 18 W at aggression 0/1/3 at 73–75 % RH indoors (verified on hardware), regulation needs a few watts. Regulate off, a clean Disconnect or destruction restores the captured setting; invalid inputs (no thermistor, no ambient sensor, a dew point above ambient, shorted port, failed poll) restore it too and regulation resumes when they are valid. While regulating, Output (W) is the live indicator; Power shows the Manual level Regulate off returns to (when the captured setting is Manual). It runs only while an Alpaca client is connected; after a lost link, an AlpacaBridge crash or a Pi power loss the controller keeps the last regulated level (the controller's own power-cycle behaviour is untested) and a reconnect starts with Regulate off. The 4x model is refused (untested).
  - **Protocol**: Celestron AUX frames over USB CDC-ACM (no SDK). Identity at AUX address 0xBB (GET_VERSION), port controller at 0x17.
  - **Connection**: auto-detect scans USB descriptors for vendor `15a2` / "Celestron" and confirms by the AUX identity reply, since the CGX mount shares that USB ID. An explicit `portPath` (Connection Manual) overrides it; Manual with no `portPath` refuses Connect instead of scanning.
  - **Tested model**: Celestron Smart DewHeater Controller 2x (controller firmware 1.1.1270, model 1) on Linux arm64 (Raspberry Pi 4, Debian 13), 20 switches; for the ConformU run the heater cables were unplugged and nothing was on the 12V output, thermistor on heater 1.
  - **ConformU** 4.6.0-rc.1 (build 56430) — 0 errors / 0 issues / 0 timing, 2026-12-20, AlpacaBridge 7.0.0-beta.3 (`7cf12535d`); all members returned within their target response times. [Report](AlpacaCore/conformu/Celestron/Smart%20DewHeater%20Controller%202x/Linux-arm64.txt).
  - **7.0 validation (#3491)**: on 7.0.0-beta.3 with both dew heater ports connected (ring and thermistor on each): Manual 20 % and Auto (aggression 3) took effect on both ports; Regulate with Dew Margin 8 °C held both rings within ±0.3 °C of target for the last 5 minutes on 0.9–1.5 W; pulling the USB cable turned Connected false within 1 s, and one Connect reconnected in 1 s. This report replaces the 2026-12-03 run.
  - **Regulation, live**: checked on the same controller with the EdgeHD ring on heater 1 (2026-12-03): Dew Margin 8 °C held the ring within ±0.15 °C of target on about 1.9 W; below-ambient targets drew 0 W.

</details>

### Gemini

| Device Type | Model Series | Connection | Linux<br>(arm64) | Status |
|-------------|--------------|------------|------------------|--------|
| Power & Data Hubs Advanced 3 | Power & Data Hubs Advanced 3 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/Gemini/Power%20%26%20Data%20Hubs%20Advanced%203/) |

<details>
<summary><strong>Gemini Switch Driver Notes</strong></summary>

- **Power & Data Hubs Advanced 3** (`vendor: gemini`, `deviceType: switch`, `switchType: pdh-adv3`) — the power and USB hub as 24 Alpaca switches: USB A–F power (A/B are the USB 3.2 Gen1 ports), DC1 always-on (read-only), DC2–DC5 switched 12 V outputs, DEW6/DEW7 dew heater outputs (0–100 % PWM in Manual mode, on/off in Auto or Switch mode, the same behaviour as the vendor's Windows driver), DEW6/DEW7 mode selectors (0 Auto PID, 1 Manual, 2 Switch; runtime-only, never persisted), and read-only telemetry: input voltage, output current and power, AHT20 ambient temperature, humidity and dew point, DS18B20 lens temperature, and the two sensor-attached flags (a reading whose sensor is not attached answers an error). Auto mode needs both the AHT20 (Temp port) and the DS18B20 (Dew Temp port) plugged in; the firmware runs a PID loop that keeps the lens above the dew point. Custom switch names are runtime-only.
  - **Protocol**: vendor `>X#` ASCII serial protocol at 19200 8N1 over the hub's CH340 bridge (no SDK). Reverse-engineered from the vendor's own ASCOM driver (v2.6.0206); summary in `AlpacaCore/external/Gemini/PowerDataHubAdv3-protocol.md`. Firmware 3.0.8 or newer is required (older firmware is refused at connect, as the vendor driver does).
  - **Tested model**: Power & Data Hubs Advanced 3 (firmware 3.0.9) on Linux arm64 (Raspberry Pi, Debian 13).
  - **ConformU** 4.5.0 — ✓ 0 errors, 0 issues, 0 timing issues on the Raspberry Pi (DeviceState with all 73 properties in 43 ms against the 100 ms FAST target; every other member under 20 ms). A second clean run on an arm64 Debian 13 VM preceded it (report replaced by the 4.6.0-rc.1 run below).
  - **ConformU** 4.6.0-rc.1 (build 56430), 6.0 sweep (#2145), 2026-12-06: 0 errors, 0 warnings, 0 issues, 0 timing issues on the same hub (firmware 3.0.9) on the ToupTek StellaVita (Debian 13, kernel 6.18.50), 6.0.0~beta8 code plus #3263, ConformU on the StellaVita over localhost. While disconnected every per-switch member answers `NotConnected` and DeviceState is empty. Connect writes nothing: DC5 turned off stayed off through a Disconnect, a Connect and a service restart (#300). Pulling the USB cable latched the link fault in 6.2 s with `Connected` still true, and Disconnect then Connect recovered it in 2.6 s; on 6.0 the hub keeps `Connected` true on a lost link (decision 0009, planned), and `main` drops it (#1987). [Report](AlpacaCore/conformu/Gemini/Power%20%26%20Data%20Hubs%20Advanced%203/Linux-arm64.txt).
  - **7.0 validation (#3481)**: ConformU 4.6.0-rc.1 (build 56430) on the ZWO AirPlus RK3568 (Debian 13 trixie arm64) over localhost, 2026-12-14, the #3481 fix build on `stable/7.0` `044689d86`: 0 errors, 0 warnings, 0 issues, 0 timing issues (DeviceState with all 73 properties in 22 ms); this report replaces the 6.0 sweep run. Auto-detect Connect took 8.5 s with the panel's CH340 also on the bus (both report the same `/dev/serial/by-id` name; the hub was found on the second adapter). Pulling the hub's USB with its 12 V left on read `Connected` false 151 ms after the last true read (one ERROR "Power hub link lost on /dev/ttyUSB1: Serial link lost (errno 5)", port released); `GetSwitchValue` and `SetSwitch` then answered `NotConnected` "Gemini power hub link lost; Connect again once the hub is back" and `DeviceState` was empty. After the replug one Connect, with no Disconnect first, relinked it in 2.5 s with the reason cleared.

</details>

### iOptron

| Device Type | Model Series | Connection | Linux<br>(arm64) | Status |
|-------------|--------------|------------|------------------|--------|
| iMate PowerBox | iMate (OrangePi 3 LTS / H6) | Local GPIO (libgpiod v2) | ✓ | [ConformU Validation](AlpacaCore/conformu/iOptron/iMate%20PowerBox/) |

<details>
<summary><strong>iOptron Switch Driver Notes</strong></summary>

- **iMate PowerBox** (`vendor: ioptron`, `deviceType: switch`) — the iMate's on-board DC power ports via libgpiod v2 on `/dev/gpiochip1` (override with `gpioChip`). Exposes three switches: `DC3 (always on)` — the hardwired pass-through jack, read-only; `DC1` — GPIO line 118 (PD22); `DC2` — GPIO line 114 (PD18). Ports default to boolean on/off; DC1/DC2 can each opt into 0–100% soft-PWM dimming (per-port `pwm` flag, `pwmFrequencyHz` default 50 Hz) for dew heaters and flat panels — 50 Hz dims panels, confirmed on iMate hardware. Local GPIO only — independent of the iOptron mount RS-232 protocol; runs on the iMate itself under the [OpenAstro](https://github.com/open-astro/aw-flashtool) Armbian image (mainline kernel, Debian 13), which already ships libgpiod v2 plus a `gpio`-group udev rule for `/dev/gpiochip*`. A connect reads DC1/DC2 and changes neither (on the OpenAstro image they boot off); disconnecting does not power them off. What the ports do when AlpacaBridge starts is the `powerOnState` setting (leave, restore or off; decision 0021). Setup: [PowerPorts.md](AlpacaCore/PowerPorts.md#ioptron-imate).
  - **ConformU** 4.4.0 — ✓ validated on iMate hardware (Linux arm64; OpenAstro Armbian / mainline kernel, `/dev/gpiochip1`): 0 errors, 0 issues, 0 timing issues. Run against a mixed config (DC1 PWM with the full 0–100% sweep, DC2 boolean, DC3 read-only pass-through) so all three port types were exercised in one pass. Re-validated on the shared `SwitchDriver` base `DeviceState` (issue #107): all per-id properties + TimeStamp present and GET-consistent; slowest member 12 ms (report replaced by the 4.6.0-rc.1 run below).
  - **ConformU** 4.6.0-rc.1 (build 56430), 6.0 sweep (#2145), 2026-12-06: 0 errors, 0 warnings, 0 issues, 0 timing issues on the iMate (OrangePi 3 LTS, OpenAstro Armbian, kernel 6.18.44-current-sunxi64), 6.0.0~beta8 code, ConformU on the iMate over localhost, the same mixed config. The image has no libicu, so ConformU ran with `DOTNET_SYSTEM_GLOBALIZATION_INVARIANT=1`. While disconnected the port state members and writes answer `NotConnected` and DeviceState is empty; a write to DC3 is refused as read-only. DC1 and DC2 booted off and a port a client turned off stayed off (GPIO line low) through a Disconnect, a Connect and a service restart: Connect writes nothing ([decision 0021](docs/decisions/0021-power-port-power-on-state.md), #300). The iMate's saved 5.0.0 config loaded on the upgrade with no failed device, and a saved `pwmFrequencyHz` of 50.5 left the PowerBox unloaded and listed under failed devices while the other devices loaded (#1017). [Report](AlpacaCore/conformu/iOptron/iMate%20PowerBox/Linux-arm64.txt).
  - **7.0 validation (#3479)**: ConformU 4.6.0-rc.1 (build 56430) on the iMate (OrangePi 3 LTS, OpenAstro Armbian, kernel 6.18.33-current-sunxi64) over localhost, 2026-12-15, the same mixed config: 0 errors, 0 warnings, 0 issues, 0 timing issues. The committed report is `stable/7.0` `384ad6bed` plus #3696's lost-link message text, which touches no iOptron or soft-PWM code. ConformU ran with libicu installed (`libicu76`), not in invariant mode. Soft-PWM on the shared engine ([decision 0027](docs/decisions/0027-gpio-soft-pwm-composition.md)) dims as before: DC1's line, sampled 3,000 times per setting from the kernel's GPIO debug view, was high 9% / 24% / 49% / 75% / 90% of the time at 10 / 25 / 50 / 75 / 90, never at 0 and always at 100; DC2 drove its line high and low. A failed PWM write (rule 3: the port stops and answers `DriverException` until the next Connect) cannot be produced on this board without unbinding the H6 pin controller, which also carries its storage and network pins; the soft-PWM fake tests cover it.

</details>

### Jackery

| Device Type | Model Series | Connection | Linux<br>(arm64) | Status |
|-------------|--------------|------------|------------------|--------|
| Power station gauges (read-only) | Explorer 1000 v2 | Bluetooth LE (BlueZ) | ✓ | [ConformU Validation](AlpacaCore/conformu/Jackery/Explorer%201000%20v2%20Switch/) |

<details>
<summary><strong>Jackery Switch Driver Notes</strong></summary>

- **Explorer 1000 v2** (Model JE-1000D; `vendor: jackery`, `deviceType: switch`) — six read-only gauges: Battery (%), Input Power and Output Power (W), Battery Temperature (deg C), Hours To Empty and Hours To Full (h; 99.9 when not discharging or not charging, as the Jackery app shows it). Every write is refused and the names are fixed. The names carry the unit because an Alpaca Switch has no unit field.
  - **Connection**: shares the unit's one Bluetooth session with the Jackery SafetyMonitor, so give both the same serial; the second to connect joins the open link at once. The cold-connect note under the SafetyMonitor applies.
  - **Tested model**: the same Explorer 1000 v2 on the StellaVita; on the rig the gauges matched the unit (75 %, 8 W out, 22.5 deg C, 57 h to empty). Re-checked on the ASIAIR Plus 2026-12-20: 94 %, 0 W in, 2 W out, 23.6 deg C, matching the unit's screen.
  - **ConformU** 4.6.0-rc.1 (build 56430) — 0 errors / 0 issues / 0 timing, 2026-12-20, AlpacaBridge built from `stable/7.0` commit `3c12b7148` (package 7.0.0~beta3), ConformU on the ZWO ASIAIR Plus (Raspberry Pi CM4, Debian 13 trixie, BlueZ 5.82, on-board radio) over localhost. [Report](AlpacaCore/conformu/Jackery/Explorer%201000%20v2%20Switch/Linux-arm64.txt). It also passed ConformU 4.6.0-rc.1 (0 errors / 0 issues / 0 timing) on the RK3568 ASIAIR Plus (stock 4.19 kernel, BlueZ 5.82, on-board radio) the same day, connecting in 3 s; that report is not committed.

</details>

### OnStep

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| DIY OnStepX controller (CNC Shield V3, ESP32), switch | USB/Serial, Wi-Fi | ✓ | [ConformU Validation](AlpacaCore/conformu/OnStep/DIY%20OnStepX%20CNC3%20ESP32%20Switch/) |

<details>
<summary><strong>OnStep Switch Driver Notes</strong></summary>

- **Driver**: the OnStep driver's Switch (an OnStepX controller's auxiliary features: on/off, PWM and dew heater outputs), sharing the telescope's link. See the OnStep driver notes under Telescope Drivers.
- **Tested build (DIY OnStepX CNC3 ESP32)**: an ESP32 (WROOM-32E) on a CNC Shield V3, official OnStepX 10.30h with `PINMAP CNC3` (Config.h and pin-map settings only, no firmware code changes), TMC2209 drivers (standalone) on RA and Dec, TMC2208 drivers (standalone) on the focuser and the rotator, and two auxiliary features (an on/off switch and a PWM output). ConformU 4.6.0-rc.1 (build 56430) ran on a Raspberry Pi 5 (Linux arm64) against localhost, over USB (CH340, 9600 baud) and over Wi-Fi (the controller's command channel, port 9998) on 2026-12-30 with a build of `main` at `ec0d3a351` (#3923): 0 errors, 0 warnings, 0 issues and 0 timing violations on each. The 7.0 checks of #3494 ran on OnStepX 10.27m (10.30b's rotator came up park-failed on every boot, hjd1964/OnStepX#158, fixed in 10.30c) and `stable/7.0` at `55fe052de`, 2026-12-17: on both links the telescope, focuser, rotator and switch shared one link and each connected and disconnected on its own, and a member racing a Disconnect answered a value or NotConnected only. Focusers 2 to 6 were not tested (one focuser on the controller).

</details>

### Player One

| Device Type | Model Series | Connection | Linux<br>(arm64) | Status |
|-------------|--------------|------------|------------------|--------|
| Thermal Switch (Dew Heater + Fan) | Cooled cameras (Uranus-C PRO) | USB (via Camera) | ✓ | [ConformU Validation](AlpacaCore/conformu/Player%20One/Uranus-C%20PRO%20Thermal%20Switch/) |

<details>
<summary><strong>Player One Switch Driver Notes</strong></summary>

- **Thermal Switch** (`vendor: playerone`, `deviceType: switch`) — exposes a cooled Player One camera's dew (lens) heater and radiator fan (`POA_HEATER_POWER` / `POA_FAN_POWER`) as 0–100% multi-value switch elements, giving clients like NINA sliders for runtime control. Binds to the camera by `cameraIndex` and shares the camera's SDK handle via reference-counted open/close, so it can connect alongside the camera device or on its own. The element list is probed per model at connect; connecting against an uncooled camera (no heater, no fan) fails with `NotImplemented`. Heater/fan are deliberately runtime-only — nothing persists across connects, so a heater turned on in December cannot silently re-apply months later. Cooling itself stays on the standard Camera interface (`CoolerOn` / `SetCCDTemperature`); the cooler is intentionally not a switch element.
  - **ConformU** 4.6.0-rc.1 (build 56430) — 0 errors / 0 issues / 0 timing, AlpacaBridge 7.0.0~beta2 with the #3639 fix on the ZWO AirPlus RK3568 (Debian 13 trixie arm64, localhost), 2026-12-13: full 0–100% heater sweep, and the fan's `Minimum: 1` floor (`SetSwitchValue(0)` rejected). [Report](AlpacaCore/conformu/Player%20One/Uranus-C%20PRO%20Thermal%20Switch/Linux-arm64.txt). It replaces the 2026-11-28 run (6.0.0-beta.6 on the ASIAIR Pro, also 0 / 0 / 0).
  - **7.0 rig check (#3480, #3639)**: Uranus-C PRO on the ZWO AirPlus RK3568, SDK 3.11.0, 2026-12-13. On the 7.0 build a pulled camera left the switch `Connected`, serving its last Heater and Fan values, until something re-enumerated (#3639). With the fix the switch is lost at its next status read, under 2 s after the pull (reason `Player One camera <SN> was removed (the SDK reported a CCD temperature of -300 C)`), a Disconnect clears the reason, and a Connect after the replug relinks in 334 ms.
  - **ConformU** 4.4.0 — ✓ validated on Uranus-C PRO hardware (Linux arm64, Raspberry Pi CM4): 0 errors, 0 issues, 0 timing issues. Full 0–100% heater sweep and the fan's `Minimum: 1` floor (fan cannot run at 0%; `SetSwitchValue(0)` correctly rejected). Re-validated on the shared `SwitchDriver` base `DeviceState` (issue #107): all per-id properties + TimeStamp present and GET-consistent in 10 ms. Heater previously verified by calorimetry (4.3.0 run): at a held −10 °C target, heater 0→100% raised steady-state cooler power ~34%→~44%, symmetric on heater-off. (4.4.0 report replaced by the 2026-11-28 run.)

</details>

### Sky-Watcher

| Device Type | Model Series | Connection | Linux<br>(arm64) | Status |
|-------------|--------------|------------|------------------|--------|
| Dew Heaters + Sensors | SynLink (RK3566) | Local kernel PWM + SARADC (sysfs) | ✓ | [ConformU Validation](AlpacaCore/conformu/Sky-Watcher/SynLink/) |

<details>
<summary><strong>Sky-Watcher Switch Driver Notes</strong></summary>

- **SynLink** (`vendor: skywatcher`, `deviceType: switch`): AlpacaBridge running on the SynLink itself (OpenAstro AraOS image, mainline 6.18 kernel). Five switches: Dew Heater 1 and 2 (jacks 11 and 12, 0-100%, the board's hardware PWM at the stock 2 s period) and read-only Input Voltage, Ambient Temperature (a 10k NTC probe in sensor port 13; with no probe, or one colder than about -10 °C, it answers an error) and SoC Temperature. The four DC outputs are always on and are not switches. Setup is in [PowerPorts.md](AlpacaCore/PowerPorts.md#sky-watcher-synlink-rk3566).
  - **ConformU** 4.6.0-rc.1 (build 56430): 0 errors / 0 issues / 0 timing, AlpacaBridge 7.0.0~beta3 at `feature/synlink-switch` `e1d6dc320`, run on the SynLink against localhost with a QHY Q-Focuser NTC probe in port 13, 2026-12-20. [Report](AlpacaCore/conformu/Sky-Watcher/SynLink/Linux-arm64.txt). The board has no libicu, so ConformU ran with `DOTNET_SYSTEM_GLOBALIZATION_INVARIANT=1`.
  - **Rig checks** (2026-12-20): after a cold boot the packaged udev rule exported `pwm0` on `pwmchip0` and `pwmchip1` with `gpio`-group write, leaving `pwmchip2` alone; the first connect took both heaters over at 0 from the boot state (disabled, polarity inversed). Dew Heater 1 at 100% measured 12.5 V on jack 11; Input Voltage read 12.77 V.

</details>

### SVBONY

| Device Type | Model Series | Connection | Linux<br>(arm64) | Status |
|-------------|--------------|------------|------------------|--------|
| Power Box | SV241 Pro | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/SVBONY/SV241%20Pro/) |

<details>
<summary><strong>SVBONY SV241 Pro Switch Driver Notes</strong></summary>

- **Build**: its own option, `ALPACACORE_ENABLE_SVBONY_POWER` (no SDK; the camera option needs the arm64 SVBONY SDK).
- **Connection**: the USB SV241 Pro (an ESP32 behind a CH340 USB serial bridge, 115200 8N1). Opening the port restarts the box when Linux raises DTR and RTS, which it does unless the port's saved speed is B0; the driver keeps the port at B0, so only the first Connect after the box is plugged in (or after another program used its port) restarts it, and that restart is logged as a warning. After a restart the outputs are at the box's power-on state (all on, on the tested box) and the Connect waits up to about 15 s for the sensors. Auto-detect probes CH340 ports (`1a86`, the box's own bridge behind its built-in USB hub) with the input-voltage read; `sv241Index` counts SV241 boxes only.
- **Switches**: 0-4 DC1..DC5, 5 USB-C with USB1-2, 6 USB3-5 (on/off); 7 the adjustable output (0..15.3 V in 0.1 V steps; SetSwitch true sets 15.3 V); 8 the dew heater PWM1 (0..253, read-only: the box runs it as its automatic dew heater and ignores writes); 9 the dew heater PWM2 (0..253); 10-15 read-only: input voltage, power, ambient temperature, humidity, dew point (computed) and lens temperature.
- **Safety**: connecting only reads the box. A write sends the target value and is read back from the box; a box that does not apply it fails the write with `DriverException`. The vendor driver's all-on/all-off toggle is not offered.
- **Protocol**: `AlpacaCore/external/SVBONY-SV241/SV241-protocol.md` (from the frames in issue #3349).
- **SV241 Pro validated**: ConformU 4.6.0 on Linux arm64, 2026-12-09 (firmware V1.3 2025-12-18): 0 errors, 0 issues, 0 timing issues. 7.0 re-validation: ConformU 4.6.0 (build 56430) on Linux arm64 against AlpacaBridge 7.0.0-beta.2 (tag `v7.0.0-beta.2`, `dce3971d4`), 2026-12-12: 0 errors, 0 issues, 0 timing issues (issue #3490).

</details>

### ToupTek

| Device Type | Model Series | Connection | Linux<br>(arm64) | Status |
|-------------|--------------|------------|------------------|--------|
| Thermal Switch (Dew Heater + Fan + Tail LED) | Cooled cameras (ATR2600M, ATR585M) | USB (via Camera) | ✓ | [ConformU Validation](AlpacaCore/conformu/ToupTek/ATR2600M%20Thermal%20Switch/) |
| Thermal Switch (ATR585M) | Cooled cameras (ATR585M) | USB (via Camera) | ✓ | [ConformU Validation](AlpacaCore/conformu/ToupTek/ATR585M%20Thermal%20Switch/) |
| StellaVita PowerBox | StellaVita (Raspberry Pi CM4 / BCM2711) | Local GPIO (libgpiod v2) | ✓ | [ConformU Validation](AlpacaCore/conformu/ToupTek/StellaVita/) |

<details>
<summary><strong>ToupTek Switch Driver Notes</strong></summary>

- **Thermal Switch** (`vendor: touptek`, `deviceType: switch`, `switchType: thermal`) — exposes a cooled ToupTek camera's anti-fog dew heater (`TOUPCAM_OPTION_HEAT`), radiator fan (`TOUPCAM_OPTION_FAN`), and tail indicator LED (`TOUPCAM_OPTION_TAILLIGHT`, on/off — turn off to avoid light leaks during imaging) as switch elements. Element ranges come from the camera (fan speed `[0, maxfanspeed]` — often a single on/off speed; heater `[0, HEAT_MAX]`); elements are capability-probed per model at connect (heater/fan via `FLAG_HEAT`/`FLAG_FAN`, the tail LED by probing the option). Binds by the camera's serial number (learned at the first connect; `cameraIndex` until then) and shares the camera's Toupcam handle via a reference-counted open, so it runs alongside the camera device. The cooler itself stays on the Camera interface (`CoolerOn` / `SetCCDTemperature`), not a switch element.
  - **ConformU** 4.4.0 — ✓ validated on ATR2600M hardware (Linux arm64): 0 errors, 0 issues, 0 timing issues. Three elements exercised: `DewHeater` (0–4), `Fan` (0–1, single-speed on this model), `TailLight` (0–1). Re-validated on the shared `SwitchDriver` base `DeviceState` (issue #107): all per-id properties + TimeStamp present and GET-consistent; slowest member 2 ms. [Report](AlpacaCore/conformu/ToupTek/ATR2600M%20Thermal%20Switch/Linux-arm64.txt). Re-validated with ConformU 4.5.3 on SDK 60.31488.20260519 (ToupTek StellaVita, Raspberry Pi CM4, PR #1147, 2026-10-25): 0 errors, 0 issues, 0 timing issues (report replaced by the 4.6.0-rc.1 run).
  - **ConformU** 4.6.0-rc.1 (build 56430) — 0 errors / 0 issues / 0 timing, ATR2600M, the `v6.0.0-beta.8` release `.deb` (`8bfe5b2a4`) on the same StellaVita (Debian 13 trixie arm64, localhost), SDK 60.31488.20260519, 2026-12-05 (issue #2131); the linked report is this run. **Run setup:** the camera turns its cooler on (target 10 °C) every time it is opened, and the switch refuses fan off while the cooler runs (below), so connect the camera as well and set `CoolerOn=false` before the run. A switch-only run logs that refusal as 4 ISSUEs at its fan-off step.
  - **ConformU** 4.6.0-rc.1 (build 56430) at 7.0 — 0 errors / 0 issues / 0 timing, ATR2600M, the #3643 fix build on `stable/7.0` (`94e43b744` plus the Player One wheel changes; the ToupTek sources are as at `94e43b744`, which has #3637), ZWO AirPlus RK3568 (Debian 13 trixie arm64), ConformU on the board against localhost, SDK 60.31488.20260519, 2026-12-13 (issue #3480), with the camera connected and `CoolerOn=false` as above; the linked report is this run. **7.0 rig check (#3480)**: a cable pull latched the status fault about 0.2 s after the kernel disconnect, at the third failed read, with `Connected` still true; 30 s later the switch was lost (`Connected` false, members `NotConnected` with the reason, `DeviceState` empty, one loss WARN); a Disconnect cleared the reason and Connect after the replug relinked in 0.22 s.
  - **Fan off while the cooler runs** (issue #1993): `SetSwitchValue` / `SetSwitch` of the fan to off raises InvalidOperation telling you to turn the cooler off first, and the cooler keeps running. ToupTek's technical team confirmed this is their own control logic: the cooler needs the fan to carry heat off its hot side, and the fan may run without the cooler. Rig check 2026-12-05: with the cooler at 97% power both writes were refused, and 8 s later the cooler was still on (85%, sensor 17.2 to 9.8 °C) with the fan on; with the cooler off, fan off worked. The web form's camera picker (from `GET /management/v1/thermalcameras?vendor=touptek`) listed the ATR2600M with nothing preselected and refused to save until it was picked. ToupTek cameras are listed by enumeration index and the listing has no serial: the first connect of a picked camera learns its serial number, and the switch opens that camera from then on (issue #4124).
- **StellaVita PowerBox** (`vendor: touptek`, `deviceType: switch`, `switchType: stellavita`) — the StellaVita's four on-board 12V DC ports via libgpiod v2 on `/dev/gpiochip0` (fixed; the server refuses any other `gpioChip`). Exposes Port 1–4 mapped to BCM GPIO 18/10/17/4 (on BCM2711 the libgpiod line offset equals the BCM GPIO number); mapping verified on hardware against the board's `gpio=18,10,17,4,9,11=op,dh,pu` config.txt directive. GPIO 9/11 power the on-board Cypress USB hub and are deliberately not exposed. All four ports are boolean on/off by default; each can opt into 0–100% soft-PWM dimming (per-port `pwm` flag, `pwmFrequencyHz` default **100 Hz** — tested best on StellaVita, dims flat panels smoothly without 50 Hz flicker). Local GPIO only — independent of the ToupTek camera/focuser SDK; runs on the StellaVita itself (arm64). A connect reads each port and changes none (the `gpio=` boot line powers them on); disconnecting does not power them off. What the ports do when AlpacaBridge starts is the `powerOnState` setting (leave, restore or off; decision 0021). Setup: [PowerPorts.md](AlpacaCore/PowerPorts.md#touptek-stellavita-raspberry-pi-cm4).
  - **ConformU** 4.4.0 — ✓ validated on StellaVita hardware (Linux arm64; Raspberry Pi CM4, Debian 13 Trixie, `/dev/gpiochip0`): 0 errors, 0 issues, 0 timing issues. Run against a mixed config (Port 1 PWM with the full 0–100% sweep, Ports 2–4 boolean) so both the boolean and soft-PWM paths were exercised in one pass; DeviceState reported all 4 ids + TimeStamp via the shared `SwitchDriver` base in 9 ms.
  - **ConformU** 4.6.0-rc.1 (build 56430), 6.0 sweep (#2145), 2026-12-06: 0 errors, 0 warnings, 0 issues, 0 timing issues on the same StellaVita (Debian 13 trixie arm64, localhost), 6.0.0~beta8 code, the same mixed config. It replaces the 4.4.0 report. While disconnected the port state members answer `NotConnected` and DeviceState is empty. A port a client turned off stayed off (GPIO line low) through a Disconnect, a Connect and a service restart: Connect writes nothing ([decision 0021](docs/decisions/0021-power-port-power-on-state.md), #300). [Report](AlpacaCore/conformu/ToupTek/StellaVita/Linux-arm64.txt).
  - **7.0 validation (#3479)**: ConformU 4.6.0-rc.1 (build 56430) on the same StellaVita (Raspberry Pi CM4 Rev 1.1, kernel 6.18.34+rpt-rpi-v8) over localhost, 2026-12-15, the same mixed config: 0 errors, 0 warnings, 0 issues, 0 timing issues; it replaces the 6.0 report. The committed report is `stable/7.0` `384ad6bed` plus #3696's lost-link message text, which touches no ToupTek or soft-PWM code. Soft-PWM on the shared engine ([decision 0027](docs/decisions/0027-gpio-soft-pwm-composition.md)) dims as before: Port 1's line (GPIO 18), sampled 3,000 times per setting from the kernel's GPIO debug view, was high 9% / 25% / 49% / 74% / 90% of the time at 10 / 25 / 50 / 75 / 90, never at 0 and always at 100. The driver claimed GPIO 18, 10, 17 and 4 only; GPIO 9 and 11 (the USB hub) stayed unclaimed. No configuration marks a StellaVita port read-only (the catalog reads only each port's name and `pwm`), so "a read-only port is not claimed" is a code path the fake tests cover, not a hardware check; a failed PWM write likewise cannot be produced on the board and is fake-covered.

</details>

### WandererAstro

| Device Type | Model Series | Connection | Linux<br>(arm64) | Status |
|-------------|--------------|------------|------------------|--------|
| WandererBox Pro V3 Power Box | WandererBox Pro V3 | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/WandererAstro/WandererBox%20Pro%20V3/) |

<details>
<summary><strong>WandererAstro Switch Driver Notes</strong></summary>

- **WandererBox Pro V3** (`vendor: wandererastro`, `deviceType: switch`, `switchType: wandererbox-pro-v3`) — the 11-port power box as 24 Alpaca switches: DC1/DC2 always-on rails (read-only), DC3-4 adjustable output (on/off + 5.0–13.2 V setpoint, 0.1 V steps), DC5/6/7 PWM dew heaters (0–255), DC8-9/DC10-11 switched pairs, five USB power groups, and ten read-only sensor switches (input voltage, three currents, ambient temp/humidity, dew point, three temperature probes; a sensor that is not connected answers an error). Dew-heater auto modes (dew-point/constant-temperature) stay device-side — set them in WandererEmpire; the driver writes manual PWM only, matching the vendor's own ASCOM driver.
  - **Protocol**: WandererBox streamed-status serial protocol at 19200 8N1 (no SDK). Reference: INDI `wandererbox_pro_v3`.
  - **Tested model**: WandererBox Pro V3 (firmware 20250410) on Linux arm64 (Debian 13).
  - **ConformU** 4.4.0 — ✓ 0 errors, 0 issues, 0 timing issues (report replaced by the 4.6.0-rc.1 run below).
  - **ConformU** 4.6.0-rc.1 (build 56430), 6.0 sweep (#2145), 2026-12-06: 0 errors, 0 warnings, 0 issues, 0 timing issues on the same box (firmware 20250410) on an iOptron iMate (OpenAstro Armbian, kernel 6.18.44), 6.0.0~beta8 code plus #3263, ConformU on the iMate over localhost. While disconnected every per-switch member answers `NotConnected` and DeviceState is empty. Connect writes nothing: DC10-11 turned off stayed off through a Disconnect, a Connect and a service restart (#300). Pulling the USB cable latched the link fault in 9.7 s with `Connected` still true, and Disconnect then Connect recovered it in 2.9 s; on 6.0 the WandererAstro drivers keep `Connected` true on a lost link (decision 0009, planned), and `main` drops it (#1988). [Report](AlpacaCore/conformu/WandererAstro/WandererBox%20Pro%20V3/Linux-arm64.txt) (replaced by the 7.0 run below).
  - **7.0 validation (#3482)**, 2026-12-14: ConformU 4.6.0-rc.1 (build 56430), 0 errors, 0 warnings, 0 issues, 0 timing issues on the same box (firmware 20250410, powered from USB only, so Input Voltage reads 0) on a ZWO AirPlus-RK3568 (Debian 13, kernel 4.19.219), stable/7.0 code plus this fix, ConformU on the board over localhost, `connectionType: auto`. The first auto-detect run failed: `Connect()` passed ConformU's 5 s limit twice, because the scan read one status frame and the Connect reopened the port and waited for the next (the box sends one every 3.23 s; auto Connects took 4.6-6.9 s). With the scan's frame landed as the Connect's first frame (issue #3482), auto Connects take 0.2-1.7 s and the run is clean; a run on a fixed `/dev/serial/by-id` port also passed before the fix. Pulling the USB cable: the driver logged `WandererBox link lost on /dev/ttyUSB0: Serial link lost (errno 5) (port released)`, the next 4 Hz sample read `Connected` false, and a switch read and `SetSwitch` answered `NotConnected` "WandererBox link lost; Connect again once the box is back" with DeviceState empty. After the replug one `Connect` with no Disconnect relinked in 1.5 s with live status (DC1 on, full DeviceState). Not run: the silent-device latch (the box is powered from its USB link, so it cannot fall silent with the link up, and an `stty` baud change was undone by the driver within 0.5 s: `Line settings ... were changed by another program while this driver held it; restored them`); it is covered by the fake stream tests. [Report](AlpacaCore/conformu/WandererAstro/WandererBox%20Pro%20V3/Linux-arm64.txt).

</details>

### ZWO

| Device Type | Model Series | Connection | Linux<br>(arm64) | Status |
|-------------|--------------|------------|------------------|--------|
| Dew Heater | ASI2600MC Pro | USB (via Camera) | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/Dew%20Heater%20Switch/) |
| Dew Heater | ASI2600MM Pro | USB (via Camera) | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/Dew%20Heater%20Switch/) |
| ASIAIR Pro 12V Power | ASIAIR Pro (Pi 4) | Local GPIO (libgpiod v2) | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/ASIair%20Pro/) |
| ASIAIR Plus 12V Power | ASIAIR Plus (Pi CM4) | Local GPIO (libgpiod v2) | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/ASIair%20Plus%20(Pi%20CM4)/) |
| ASIAIR Plus 12V Power | ASIAIR Plus (RK3568) | `/dev/pwm-gpio-misc` ioctl (ZWO `pwm_gpio.ko` or `pwm_gpio_compat`) | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/ASIair%20Plus%20(RK3568)/) |

<details>
<summary><strong>ZWO Switch Driver Notes</strong></summary>

- **Dew Heater** (`switchType: dewheater`) — exposed when the camera reports the SDK control `ASI_ANTI_DEW_HEATER`. Bind to a camera via `cameraIndex` / `cameraId`.
  - **ConformU** 4.6.0-rc.1 (build 56430) — 0 errors / 0 issues / 0 timing, ASI2600MM Pro with the camera driver sharing the camera's open, 2026-11-03, run on the CM4 rig (Debian 13 trixie arm64, StellaVita board, ASI SDK 1.41.0.0) over localhost against a test build of PR #2006 head `e07c8ca6` (`main` with #2003 and #1668); this is the linked report. Earlier: 4.6.0-rc.1, 0 errors / 0 issues / 0 timing, Linux arm64 (Armbian trixie), ASI6200MM Pro with the camera driver sharing the camera's open, at PR #1952 head `5d46b9de` (issue #1667, 2026-11-01). A 4.5.3 regression run at commit `0170dcc2` (2026-11-02), 0 errors / 0 issues, is not a committed report. Neither covers a replug; see the ASI6200MM Pro notes under ZWO cameras. Earlier: 4.5.3 on the same camera with the code merged in #1935 (2026-11-01); 4.4.0, 0 errors / 0 issues / 0 timing, Debian 13 Trixie, ASI2600MM Pro. Re-validated on the shared `SwitchDriver` base `DeviceState` (issue #107): all per-id properties + TimeStamp present and GET-consistent; slowest member 10 ms.
- **ASIAIR Pro 12V Power** (`switchType: asiair`) — four on-board 12V DC ports via libgpiod v2. Default Pi 4 layout: Port 1 = GPIO 12, Port 2 = GPIO 13, Port 3 = GPIO 26, Port 4 = GPIO 18 on `/dev/gpiochip0`. Ports are boolean by default; set `"pwm": true` for a 0–100% soft-PWM channel (default 1 kHz, via `pwmFrequencyHz`). Runs on the ASIAIR itself; arm64-only (re-image the stock 32-bit OS) with the stock `pigpiod`/`zwoair_imager` disabled. Setup: [PowerPorts.md](AlpacaCore/PowerPorts.md).
  - **7.0 validation (#3478)**: ConformU 4.6.0-rc.1 (build 56430) — 0 errors / 0 issues / 0 timing, `stable/7.0` at `b4dd109ed` (`7.0.0~beta3`) on the ASIAIR Pro (Raspberry Pi 4, Debian 13 trixie arm64, localhost), 2026-12-19, mixed 2 PWM (Ports 1 and 2) + 2 boolean; this is the linked [report](AlpacaCore/conformu/ZWO/ASIair%20Pro/Linux-arm64.txt). An out-of-range `SetSwitchValue` answered InvalidValue while disconnected. Port 1 soft-PWM duty, sampled from `/sys/kernel/debug/gpio` at random intervals, read 9.6 / 30.1 / 50.1 / 70.6 / 90.3% for 10 / 30 / 50 / 70 / 90% (a fixed-rate sampling loop aliases against the 1 kHz period and reads wrong).
  - **ConformU** 4.6.0-rc.1 (build 56430) — 0 errors / 0 issues / 0 timing, AlpacaBridge 6.0.0-beta.6 on the ASIAIR Pro (Raspberry Pi 4, Debian 13 trixie arm64, localhost), 2026-11-29 UTC, mixed 2 PWM (Ports 1 and 2, full 0–100% sweeps) + 2 boolean, as the 4.4.0 run (report replaced by the 7.0 run). On 2026-11-28 a cold boot without the `config.txt` `gpio=12,13,26,18=op,dh,pu` line left all four ports off, and Connect kept them off under the default `leave` policy (#300).
  - **ConformU** 4.4.0 — 0 errors / 0 issues / 0 timing, Linux arm64 (Raspberry Pi 4, Debian 13 Trixie). Mixed 2 PWM (full 0–100% sweeps) + 2 boolean config. Re-validated on the shared `SwitchDriver` base `DeviceState` (issue #107): all 4 ids × per-id properties + TimeStamp, GET-consistent in 11 ms. (4.4.0 report replaced by the 2026-11-29 run.)
- **ASIAIR Plus 12V Power — Pi CM4** (`switchType: asiair-plus-picm4`) — the CM4 ASIAIR Plus (Raspberry Pi Compute Module 4, BCM2711) shares the Pro's wiring exactly (GPIO 12/13/26/18 on `/dev/gpiochip0`, active-high, default-on), verified against live hardware (GPIO13 read back at 59%, GPIO26 at 34%). Reuses the `asiair` driver and `default_asiair_pro_config()` unchanged — `asiair-plus-picm4` is a thin router/UI alias, not a separate driver. Same arm64 / disable-stock-daemons constraints as the Pro. Setup: [PowerPorts.md](AlpacaCore/PowerPorts.md).
  - **7.0 validation (#3478)**: ConformU 4.6.0-rc.1 (build 56430) — 0 errors / 0 issues / 0 timing, `stable/7.0` at `b4dd109ed` (`7.0.0~beta3`) on the CM4 ASIAIR Plus (Raspberry Pi Compute Module 4 Rev 1.0, localhost), 2026-12-19, mixed 2 PWM (DC 3 and DC 4) + 2 boolean; this is the linked [report](AlpacaCore/conformu/ZWO/ASIair%20Plus%20(Pi%20CM4)/Linux-arm64.txt). An out-of-range `SetSwitchValue` or switch id answered InvalidValue while disconnected; DC 2 switched off and on at the pin.
  - **ConformU** 4.4.0 — 0 errors / 0 issues / 0 timing, Linux arm64 (Raspberry Pi CM4, Debian 13 Trixie). Mixed 2 PWM (full 0–100% sweeps) + 2 boolean config. Re-validated on the shared `SwitchDriver` base `DeviceState` (issue #107): all 4 ids × per-id properties + TimeStamp, GET-consistent in 9 ms. (4.4.0 report replaced by the 7.0 run.)
- **ASIAIR Plus 12V Power — RK3568** (`switchType: asiair-plus-rk3568`) — Rockchip RK3568 ASIAIR Plus via the kernel module on `/dev/pwm-gpio-misc` (reverse-engineered header at `AlpacaCore/src/vendors/zwo/pwm_gpio.h`): ZWO's `pwm_gpio.ko` on the stock kernel (4.19.219), or the clean-room `pwm_gpio_compat` on the OpenAstro mainline image (Armbian 6.18, built by `rk-flashtool`). `PwmGpioMiscBackend` tells them apart from the device's sysfs driver at open and logs which one it found. Port lines 0–3 → kernel ioctl indices 4–7 (DC1–DC4). On stock it keeps the original, shifted decode of ZWO's ioctl numbers, the field-validated path: there the raw `SET_LEVEL` is inverted (`level=0` ⇒ port ON), an artifact of that decode, and the backend hides it. On `pwm_gpio_compat` it uses the corrected numbering, `SET_LEVEL` 1 = ON; that image was validated on hardware for 7.0 (#3478). Either way ASCOM `value=1` = on. PWM is userspace soft-PWM (default **50 Hz**, matching the stock daemon's `period_ns = 20,000,000`); the module's own PWM looked unreachable under the shifted decode, is not used, and GPIO bank 4 has no hardware PWM mux. Needs one of the two modules loaded, plus the `99-zwo-asiair-plus.rules` udev rule and `gpio`-group membership. Setup: [PowerPorts.md](AlpacaCore/PowerPorts.md).
  - **7.0 validation, stock kernel (#3478)**: ConformU 4.6.0-rc.1 (build 56430) — 0 errors / 0 issues / 0 timing, `stable/7.0` at `b4dd109ed` (`7.0.0~beta3`) on Debian 13 trixie arm64 with the stock 4.19.219 kernel and `pwm_gpio.ko` (legacy ioctl numbering, as logged at open), localhost, 2026-12-19, mixed 2 PWM (DC 1 and DC 2) + 2 boolean; this is the linked [report](AlpacaCore/conformu/ZWO/ASIair%20Plus%20(RK3568)/Linux-arm64.txt). DC 3 and DC 4 went `out lo` when off and back to `in hi` when on (DC1 = gpio4 pin 22, DC2 = 21, DC3 = 18, DC4 = 19); DC 1 and DC 2 duty read within one point of 10 / 50 / 90%. An out-of-range `SetSwitchValue` answered InvalidValue while disconnected.
  - **7.0 validation, OpenAstro mainline image (#3478)**: ConformU 4.6.0-rc.1 (build 56430) — 0 errors / 0 issues / 0 timing, `stable/7.0` at `b4dd109ed` (`7.0.0~beta3`) on the rk-flashtool mainline image (Armbian 6.18.43-current-rockchip64, `pwm_gpio_compat`, built 2026-11-25), localhost, 2026-12-19, same port setup; [report](AlpacaCore/conformu/ZWO/ASIair%20Plus%20(RK3568)/Linux-arm64-mainline.txt). The DC ports switch on this image: DC 3 and DC 4 drove `idx6`/`idx7` hi and lo with `GetSwitch` agreeing, DC 1 and DC 2 duty read 9.6 / 48.9 / 92.0% and 90.6 / 50.0 / 10.1% for 10 / 50 / 90% and 90 / 50 / 10%, and a reconnect read the pad levels back (100, 0, on, off; #3567). After the flash all four ports came up off (`out lo`), and Connect reported them off. ConformU needed `libicu76` installed on the image.
  - **ConformU** 4.4.0 — 0 errors / 0 issues / 0 timing, Linux arm64 (kernel 4.19.219 + stock `pwm_gpio.ko`). Mixed 1 PWM (full 0–100% sweep through the ioctl soft-PWM) + 3 boolean config. Re-validated on the shared `SwitchDriver` base `DeviceState` (issue #107): all 4 ids × per-id properties + TimeStamp, GET-consistent in 14 ms (report replaced by the 7.0 stock-kernel run). This run also proved the fixed `.deb` packaging end-to-end on a stock-kernel box (bundled `99-zwo-asiair-plus.rules` + postinst `gpio` group creation — previously the device was EACCES-dead unless the shell installers had run).

</details>

[↑ Back to top](#alpacabridge-supported-drivers)

## Telescope Drivers

### Celestron

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| CGX-L | USB/Serial (hand controller) | ✓ | [ConformU Validation](AlpacaCore/conformu/Celestron/) |
| CGX | USB (direct AUX) or WiFi (SkyPortal adapter) | ✓ | [ConformU Validation](AlpacaCore/conformu/Celestron/CGX/) |

<details>
<summary><strong>Celestron Driver Notes</strong></summary>

#### Hand-controller backend

- **Protocol**: NexStar HC serial protocol with MC passthrough (P-command) for per-axis control.
- **Connection**: USB/Serial via hand controller.
- **Required firmware**: Driver is built and tested against **HC (GEM) 5.35.3179** and **MC 7.18.5020**. Other firmware versions are not supported — behavior on earlier or later firmware has not been validated and may differ in slew, tracking, and pier-side semantics.
- **Required HC startup**: Power mount on, press Enter through Switch Position → Location → select **Last Alignment** → Enter. HC must show **"CGX-L Ready"** before connecting the driver. Slews are refused until the mount reports aligned or a `SyncToCoordinates` has been performed in the current driver session.
- **Location/time**: `SiteLatitude`, `SiteLongitude`, and `UTCDate` writes go to the hand controller, also when the mount is aligned; the driver refuses them only while the mount moves. A clock change after a star alignment shifts the pointing model by that change. Set the site and the time before you complete the alignment, and stop your client from writing them afterwards. With `syncTimeOnConnect` on, each connect can also write the clock.
- **RA slew offset**: Driver learns a running-average RA undershoot correction and pre-biases subsequent slews (adaptation matches INDI's `SlewOffsetRa`). CGX-L fw 7.18 does not track during a goto, causing consistent RA undershoot without this compensation.
- **Post-slew tracking**: Tracking is re-asserted via the top-level `T` set-tracking-mode command after each slew completes; CGX-L fw 7.18 does not auto-resume tracking after goto.
- **Pulse guiding**: Uses native MC_AUX_GUIDE (0x26) hardware command via the autoguider port. The firmware times the pulse internally — no software sleep or encoder math required. Position hold/correction pattern bridges the gap between the low-level firmware command and ASCOM coordinate expectations.
- **Pier side**: `SideOfPier` reports actual pier side via the HC `p` command (`W` = pierWest, `E` = pierEast).
- **Park position**: `Park` goes to the `SetPark` position when one was set since the server started. Otherwise it goes to a default, computed at each Park: Az 0, Alt 0 (level, pointing north) on an Alt-Az mount, and 0.5 degrees from the visible celestial pole with the counterweights down on an equatorial mount or an unknown model (#4186). The handset GoTo takes RA and Dec, so the default needs the site; with no site known, Park parks at the current position and logs a warning (#3204). Covered on the fake mount only.
- **GPS status**: when the connect finds the GPS module on the AUX bus, `Action("gps_status")` (listed in `SupportedActions`) returns `{"fix":<bool>,"latitude":<deg|null>,"longitude":<deg|null>,"elevation":null}` read from the module itself, so a client can tell the site came from GPS. Coordinates are `null` without a link; the mount does not report elevation. Covered on the fake mount only (no rig run).
- **Fork mounts on a wedge (not hardware-validated)**: with the device's Alignment Mode setting at `equatorial`, a fork model reports `AlignmentMode` Polar and `Tracking=true` selects EQ tracking (mode 2 north, 3 south). This is covered by unit tests on the fake mount only; there is no ConformU run on a wedged fork mount yet, so `SideOfPier` and `DestinationSideOfPier` on a wedge are unchecked. The default (`auto`) keeps the nominal Alt-Az classification for forks.

#### Direct USB backend

- **Validated hardware/scope**: On 2026-12-30, a bare northern CGX passed ConformU 4.6.0.56430 over direct USB (`cdc_acm`). The OPi6 ran the arm64 development build at `e05af4f78` (#4316). Both guide rates were 0.5x sidereal. `UTCDate` reads the host clock. On this NTP-synchronized board, a write returns `PropertyNotImplemented` (#2166). On attempt 7, all 103 timing checks passed with 0 errors, 0 warnings and 0 issues. [Privacy-scrubbed report](AlpacaCore/conformu/Celestron/CGX/Linux-arm64-usb.txt); [earlier lab evidence (run 5)](docs/celestron-cgx-usb-motion.md#run-5-passing-qualification-and-final-software-verification).
- **Configuration/reference**: select `protocol="cgx-aux"`, serial transport, explicit USB `portPath`, `siteLatitude` and `siteLongitude`; the AUX link is 115200 baud. No HC startup/alignment sequence is required for this backend. Connect does not home or write labels: explicitly FindHome to establish the encoder reference, then Sync as needed. A Sync more than 5 degrees on the sky from the current position is refused with `InvalidValue`, and after FindHome the mount points at the pole, so slew near the target first, then Sync (this applies over WiFi too). Reference retention is limited to a verified, exclusively owned logical reconnect; it is not persistence across restart or proof against controller resets/HC interference.
- **Raspberry Pi 5 (issue #2234)**: on a Pi 5 the stock `cdc_acm` driver kills the whole RP1 USB controller ("HC died") when it binds the CGX (`15a2:a50f`): its probe sends `SET_LINE_CODING`, which the CGX never completes. AlpacaBridge does not need to open the port for it to happen, and every other device on that controller drops too until a reboot. The workaround is an opt-in host step, not part of `host_setup.sh`: a guard script, a udev rule and a modprobe.d file keep `cdc_acm` off the CGX's control interface and bind its data interface to the generic `usbserial` driver; then set `portPath` to `/dev/serial/by-id/usb-Celestron_CGX__CGX_v1-if01-port0`. The files, the undo steps and the trade-off (every USB interface then gets its driver through the udev rule) are in [docs/celestron-cgx-pi5-usb.md](docs/celestron-cgx-pi5-usb.md). The same mount works on `cdc_acm` on the OPi6-class host of the report above.
- **Qualification limits**: this pass covers this CGX at a northern site, not direct-USB CGX-L, southern operation or optical pointing accuracy. CGX-L motors (model `0x18xx`) are accepted but not qualified on hardware. On this mount the first Dec guide pulse after a reversal, in either direction, reads +0.5 to +0.8" long, occasionally up to +1.9" (the [2026-11-22 diagnosis](docs/celestron-cgx-usb-motion.md#2026-11-22-dec-reversal-take-up-diagnosis); earlier runs saw up to 2.8" and the 2026-12-13 Wi-Fi runs up to 3.0"). It is a fixed distance taken up by the first motion after the Dec motor reverses, whatever the pulse length; the AUX guide commands are identical apart from the sign. `MC_GET_POS_BACKLASH` and `MC_GET_NEG_BACKLASH` return 0, so the controller's anti-backlash is off and the take-up is mechanical. RA is not affected while tracking. ConformU's 1.0" PulseGuide Dec tolerance can fail now and then on such a pulse: eight runs of the 2026-11-06 build stopped on it (+1.3-2.1"), across two operator Dec gear adjustments, and three runs of v6.0.0-beta.2 (+1.2-2.0"); the published runs stayed within it. The 2026-10-31 0.5x PulseGuide North ISSUE (+39.2" measured, +37.6" expected) fits the same effect. Users should use the guider's Dec backlash compensation (PHD2) or guide Dec in one direction only. Both reports redact the site, site-derived coordinates, UTCDate, TimeStamp and time zone. Log timestamps remain visible.

#### SkyPortal WiFi backend

- **Validated hardware/scope**: On 2026-12-30, the same CGX and development build passed ConformU 4.6.0.56430 over SkyPortal Wi-Fi (Gen4, Telit WE310G4) in Direct Connect mode. All 103 timing checks passed with 0 errors, 0 warnings and 0 issues. The first run on the test board exceeded the Dec guide tolerance by measuring 1.7 arcsec of excess travel. The second passed. A setup client held the connection after FindHome, so the socket stayed open when ConformU disconnected and reconnected. [Privacy-scrubbed report](AlpacaCore/conformu/Celestron/CGX/Linux-arm64-wifi.txt).
- **Configuration**: `protocol="cgx-aux"`, `connectionType="network"`, the adapter's `host` (its address or a host name) and `tcpPort` 2000, plus `siteLatitude` and `siteLongitude`. **Find adapter** on the device form listens 5 s for the adapter's UDP beacon on port 55555 and fills in its address.
- **Adapter modes**: both work. Either this board joins the adapter's own network (`Celestron-XXXX`), or the adapter is in station mode on this board's own AlpacaBridge hotspot (2.4 GHz). ConformU ran on the board's hotspot on 2026-12-13 and on the adapter's own network on 2026-12-30.
- **Reconnect**: the last client's Disconnect closes the socket and drops the home reference. Run FindHome again when opening a new connection ([decision 0011](docs/decisions/0011-cgx-logical-reference-continuity.md): the encoder reference is not trusted across a session).
- **Lost replies**: the adapter sometimes drops a request. Over WiFi only, a lost reply is re-sent for reads and absolute tracking-rate writes, never for a GOTO or other motion; a lost motion reply is checked against the axis status instead.
- **Qualification limits**: The first five Wi-Fi runs on 2026-12-13 stopped on Dec guide pulses that travelled 1.4 to 3.0 arcsec farther than expected (1.0 arcsec tolerance). See the Dec reversal notes under direct USB above. ConformU did not test closing and reopening the Wi-Fi socket. Coverage was limited to a northern CGX. CGX-L motors (model `0x18xx`) are accepted, over WiFi and USB, but not qualified on hardware.

</details>

### iOptron

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| HEM27 series | USB/Serial, Wi-Fi | ✓ | [ConformU Validation](AlpacaCore/conformu/iOptron/HEM27) |
| HAE43 series | USB/Serial, Wi-Fi | ✓ | [ConformU Validation](AlpacaCore/conformu/iOptron/HAE43) |
| HAE29C | USB/Serial, Wi-Fi | ✓ | [ConformU Validation](AlpacaCore/conformu/iOptron/HAE29C) |
| HAE16 EQ | USB/Serial | ✓ | [ConformU Validation](AlpacaCore/conformu/iOptron/HAE16) |


<details>
<summary><strong>iOptron Driver Notes</strong></summary>

- **Protocol**: iOptron Mount RS-232 Command Language Version 3.10 (January 4th, 2021)
- **Connection**: USB/Serial or Wi-Fi (TCP). Auto-detection supported for both, chosen by the connection type: `connectionType: "auto"` scans serial ports only, and `"network"` with a blank host runs network discovery. `auto` does not fall back to the network.
- **Serial auto-detection**: Scans `/dev/serial/by-id/` for Prolific, FTDI, CP210x, Silicon Labs, and generic USB-serial devices and probes each with an iOptron `:MountInfo#` query at 115200 baud. The scan also checks raw ports by USB descriptor. The 4-byte model code response (no `#` terminator) is mapped to a human-readable mount name (e.g., `0025` → HEM27) using the current INDI v3 model table.
- **Network auto-detection**: When the connection type is Network and the host is blank, the driver runs a multi-phase discovery: (1) probes well-known iOptron Wi-Fi module addresses (`10.10.100.254`, `10.10.100.1`, `192.168.100.1`) on ports 8899 and 4030; (2) if no mount found, queries the default gateway on each local interface (iOptron mounts act as the AP gateway); (3) if still not found, scans all hosts on each local subnet (up to /24) with parallel non-blocking TCP connect probes. Each candidate is verified with a `:MountInfo#` query before being accepted.
- **GPS status**: `Action("gps_status")` (listed in `SupportedActions` while connected) returns `{"fix":<bool>,"latitude":<deg|null>,"longitude":<deg|null>,"elevation":null}`. The fix and the receiver's site come from the `:GLS#` GPS digit (2 = valid GPS data) with no extra command; without a fix the stored site is not reported. Covered on the fake mount only (no rig run).
- **Mount identification**: On connect, the driver queries `:MountInfo#` and maps the model code to a name displayed in `Name` (e.g., "iOptron HEM27") and server logs. The `UniqueID` is the ID stored with the configured device (a minted GUID or a kept ID; decision 0018), not the model. 60+ models supported including CEM, GEM, HEM, HAE, HAZ, and SkyHunter series.
- **Wi-Fi reliability**: Network (TCP) connections drain stale acknowledgment bytes from blind commands to prevent buffer accumulation on the mount's Wi-Fi module. `IsPulseGuiding` uses lock-free atomics to meet the ConformU fast response target over high-latency links.
- **Tested firmware**: Driver tested on **HEM27** with main board firmware **V240121** and hand controller firmware **V241201**, on **HAE29C EQ** (model code 0036, current firmware as of 2026-07-14), and on **HAE16 EQ** (model code 0012, main/RA/Dec firmware 241201, the latest HAE package as of 2026-08-26). Other firmware versions and models may work but have not been individually verified.
- **HAE29C firmware quirks**: The driver carries three hardware-verified workarounds gated strictly to model code 0036 (other models are unaffected): (1) `:MP1#` park slews complete physically but never report status 6 — the driver sends `:ST0#` to finalize once the mount is stationary at the park target; (2) a park issued while already at the park position wedges the same way and gets the same finalizer; (3) GOTO stops compensating sidereal motion during its final ~1 s approach, settling ~11–16 arcsec east in RA — the driver closes the residual with a duration-computed pulse-guide trim (up to 3 iterations). The GOTO trim (3) is also enabled for the **HAE16 EQ** (model code 0012), which shows the identical settle signature on firmware 241201; its park is clean, so the park finalizers (1)-(2) stay HAE29C-only.
- **ConformU**: HEM27 validated with ConformU 4.3.0 (USB and Wi-Fi); HAE29C validated on the 6.0.0~beta8 code with ConformU 4.6.0-rc.1 (build 56430) on 2026-12-05 over USB and over Wi-Fi, each 0 errors, 0 issues, 0 timing violations; FindHome answered in 0.93 s of its 1 s target over USB and in 0.052 s over Wi-Fi. Both runs used a StellaVita CM4 (Debian 13 arm64, chrony) with ConformU and AlpacaBridge on the same board: the Prolific `067b:23a3` on the board's USB port, and over Wi-Fi the mount joined the board's own access point (TCP port 8899, not 4030). They came after two fixes to the verified stop found in that day's rig check: FindHome answered in 1.84 s over USB while the AbortSlew stop check resent its stop ahead of it, and over Wi-Fi slow first reads after each stop made a stopped mount fail its AbortSlew and MoveAxis dead-man stops as still moving. The #2768 motion-safety checks (refused GoTo, landing, AbortSlew, dead-man, link loss, side of pier) passed over both transports. These reports replace the 2026-11-20 runs (Wi-Fi on the same board; USB from a dev VM with the Prolific passed through VMware), which came after the FindHome fixes of #2420 and #2432 (FindHome took 1.40 s over Wi-Fi before them). Those replaced the Raspberry Pi run of 2026-11-04 (after the decision 0016 lock conversion of #1829). That run replaced the 4.5.0 run of 2026-08-25, which verified Park and the MoveAxis stop against the 1 s asynchronous-initiator target. HAE16 EQ validated with ConformU 4.5.1 (USB, 2026-08-27, including the extended SideOfPier/DestinationSideOfPier model tests) — 0 errors, 0 issues, 0 timing violations. Earlier 4.5.0 runs on the same build were also 0 errors / 0 issues but carried two ~0.1 s FAST marks on `EquatorialSystem`/`SideOfPier` that were ConformU-side (.NET first-use per response type, fixed in 4.5.1; see ASCOMInitiative/ConformU#31).
- **7.0 validation (#3449)**: HAE29C EQ (model 0036) over USB (Prolific `067b:23a3`, 115200 baud) on the ZWO AirPlus RK3568 (Debian 13 trixie arm64, chrony), ConformU 4.6.0-rc.1 (build 56430) on the board over localhost, 2026-12-15, `stable/7.0` at `ee66a9cd9` plus the #3449 settle gate: 0 errors, 0 issues, 0 timing violations. Without the gate the 7.0.0~beta2 build had one issue, SyncToCoordinates slewing back 14.5 arcsec east in RA (twice more at 12.9 and 14.7 arcsec under the first-issue stop): since #3328 a GOTO lands on the first stopped status, which this mount reports about 0.3 s before its final ~12 arcsec RA creep ends, so the trim measured a moving mount. With the gate, 16 trims in the run each measured a settled 5 to 15 arcsec residual. Hardware checks on the beta2 build: the connect reads `:GUT#` once and sets the mount clock only from a trusted host clock (NTP synced, not synced, and trust arriving while connected); a Sync past `maxSyncOffsetDegrees` is refused and the setting widens it; raw motion commands are refused until the override is on; site writes are refused during FindHome, GoTo and MoveAxis (the meridian-flip branch was not run, `:GMT#` is not in flip mode); a GoTo the Sync offset puts past a pole is refused before the mount moves; SlewToAltAzAsync after a Sync lands on the sky point; with the mount's altitude limit at -30 every GoTo form is refused. Not producible on this mount: the jog floor (the firmware ignores every positive `:SAL` limit) and the no-site SideOfPier refusal (it always reports its stored site). The #2769 per-GOTO `:GSR#` re-read was seen after a raw `:MSR7#`, but the mount slews about 2.1 deg/s at that setting, so the slow GoTo ended before the old deadline and does not discriminate.

</details>

### OnStep

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| TeSeek HM-17 | USB/Serial, Wi-Fi | ✓ | [ConformU Validation](AlpacaCore/conformu/OnStep/TeSeek%20HM-17/) |
| DIY OnStepX controller (CNC Shield V3, ESP32) | USB/Serial | ✓ | [ConformU Validation](AlpacaCore/conformu/OnStep/DIY%20OnStepX%20CNC3%20ESP32/) |

<details>
<summary><strong>OnStep Driver Notes</strong></summary>

- **Protocol**: LX200-derived serial protocol, per the firmware's own OnStepX command reference (a copy is in `AlpacaCore/external/OnStep/`) and the firmware source; no vendor SDK. OnStep is open-source firmware for DIY/retrofit mounts, commonly run on Arduino Mega/Due, Teensy, or ESP32 boards.
- **Connection**: USB/Serial, or Network for a Wi-Fi or Ethernet OnStepX (ESP32, or the Smart Web Server add-on; #2220, validated over Wi-Fi on the TeSeek HM-17, see below): the host and TCP port are typed in (default port 9998, a persistent command channel; OnStepX closes a client of the standard channel, 9999, 2 s after it connects), nothing scans the network, an unreachable controller fails Connect within the response timeout with the host and port in the message, and a TCP hangup is a lost link at once (decision 0009), with the same relink and park rules as a pulled USB cable. Serial: default 9600 baud, 8N1.
- **Serial auto-detection** checks matching names in `/dev/serial/by-id/` first, including Arduino and Teensy boards. It then checks all matching numbered `/dev/ttyUSB` ports followed by `/dev/ttyACM` ports, in numeric order within each group. The driver probes free ports in parallel with `:GVP#` and counts each port once.
- **Tested model (TeSeek HM-17)**: OnStepX 10.23a (TeSeek build), CH340 USB-serial adapter at 9600 baud, ConformU 4.6.0-rc.1 (build 56430) run on the ASIAIR Plus (RK3568) against localhost with chrony, bare mount, 2026-11-07, on the #2179 build (SideOfPier from the `:GU#` letter, `CanSetPierSide` true; ConformU's SideOfPier write test flipped the mount from pierWest to pierEast): 0 errors, 0 warnings, 0 issues, all members within timing targets; nothing else connected to the mount when the run starts. Re-run 2026-12-13 over USB on the #3614 build (rate offsets read-only), bare mount, full profile with the ConformU 4.6.0-rc.1 build 56430: 0 errors, 0 warnings, 0 issues, all members within timing targets. Over Wi-Fi 2026-12-13 on the #3630 build with #3628 merged in (the home flags read at connect; sync reads Alt/Az back from the mount), bare mount, full profile with the ConformU 4.6.0-rc.1 build 56430: 0 errors, 0 warnings, 0 issues, all members within timing targets; FindHome answered in 0.23 s (1.19 s before #3630, when it read the home flags itself) and the connect took 1.9 s. ConformU and AlpacaBridge ran on a Raspberry Pi 5 (Debian 13 arm64, systemd-timesyncd) on the same home Wi-Fi network as the mount, whose Smart Web Server 2.08l served TCP port 9998; SyncToAltAz landed within 31" in altitude and 49" in azimuth. The reports of these runs are in git history before the #3450 refresh.
- **HM-17 validation on `main`, USB and Wi-Fi** (#3923, ConformU 4.6.0-rc.1 build 56430, ASIAIR Plus (RK3568) arm64, 2026-12-30): the [USB](AlpacaCore/conformu/OnStep/TeSeek%20HM-17/Linux-arm64-usb.txt) and [Wi-Fi](AlpacaCore/conformu/OnStep/TeSeek%20HM-17/Linux-arm64-wifi.txt) reports each passed with 0 errors, 0 warnings, 0 issues and 0 timing violations on a bare HM-17 (OnStepX 10.23a), running an all-vendor build of `main` at `ec0d3a351` over localhost. Wi-Fi went through the Smart Web Server's persistent command channel, port 9998. On both links SlewToAltAzAsync, whose end and Alt/Az correction run on the status poll (#4258), landed within ConformU's 10 arcsecond tolerance.
- **DIY OnStepX controller validation on `main`, USB** (#3923, ConformU 4.6.0-rc.1 build 56430, Raspberry Pi 5 arm64, 2026-12-30): the [USB report](AlpacaCore/conformu/OnStep/DIY%20OnStepX%20CNC3%20ESP32/Linux-arm64-usb.txt) passed with 0 errors, 0 warnings, 0 issues and 0 timing violations on the controller of the Focuser section's tested build (OnStepX 10.30h), running a build of `main` at `ec0d3a351` over localhost. Its firmware takes RightAscensionRate and DeclinationRate writes, so this run covers the rate-offset tests the HM-17 (10.23a) cannot. Over Wi-Fi the rate-offset tests fail now and then: ConformU divides each position change by the configured 10 s, but its window also holds the two rate writes (about 0.18 s each, up to 1.4 s over Wi-Fi), so RA reads about 3 to 3.5% high and Dec about 1.7%, and a slow write passes the 5% tolerance ([ConformU#46](https://github.com/ASCOMInitiative/ConformU/issues/46)). No Wi-Fi telescope report is kept for this controller.
- **HM-17 7.0 validation, USB and Wi-Fi** (its reports were replaced by the #3923 run above; #3450, ConformU 4.6.0-rc.1 build 56430, ASIAIR Plus (RK3568) arm64, 2026-12-17): the USB and Wi-Fi reports (in git history) each passed with 0 errors, 0 warnings, 0 issues and 0 timing violations on a bare HM-17 (OnStepX 10.23a), running an OnStep-only build of `stable/7.0` at `55fe052de` over localhost with chrony. Wi-Fi went through the Smart Web Server's persistent command channel, port 9998. Hardware checks on the same build, over USB and over Wi-Fi, all passed: ConformU's SideOfPier write flipped the mount pierWest to pierEast, and after GoTos to HA -1 h and HA +0.3 h SideOfPier matched DestinationSideOfPier and the mount's `:Gm#` (still pierWest just past the meridian, #2179); the four tracking rates set and read back, rate offset writes are refused (1024) and reads work; a GoTo, a Park and a FindHome stopped by the mount's horizon limit each raised the `:GU#` limit error instead of reporting done; raw motion commands are refused (1035) unless "Allow raw motion commands" is on; PulseGuide is refused during a GoTo, Park and FindHome, and on an axis MoveAxis is moving; and one bridge ran two telescopes on two OnStepX controllers (the HM-17 over Wi-Fi, a DIY ESP32 controller over USB) without one moving or disconnecting the other. A NINA meridian flip itself was not run.
- **Pulse guiding**: Native hardware pulse guide with mount-side timing (`:Mgn####`/`:Mgs####`/`:Mge####`/`:Mgw####`, milliseconds) — no software-timed stop thread required.
- **SideOfPier**: On an OnStepX German mount, the side the mount is on, from `:GU#`'s pier-side letter (`T`/`W`); the hour-angle rule when the mount reports no side (parked or at home), and on fork or alt-az mounts and OnStep 4.x. OnStepX's default preferred side (Best) keeps the mount on its side past the meridian, so the hour-angle sign was wrong there and NINA skipped its flip (#2179). `DestinationSideOfPier` models the firmware's side choice, and on an OnStepX German mount `CanSetPierSide` is true: setting `SideOfPier` flips the mount with `:MNe#`/`:MNw#` (see `.github/instructions/onstep.instructions.md`).
- **AlignmentMode**: from the mount type letter in `:GU#` (fork: Polar; alt-az and alt-alt: AltAz); OnStep 4.x sends the letter too; GermanPolar while disconnected; a status with no letter throws `DriverException` (no supported firmware omits it); connected with no `:GU#` answer since the connect it throws `DriverException`, and a latched fault throws. Not hardware-validated on a fork or alt-az mount (the HM-17 is a German mount).
- **Tracking rates, rate offsets, guide rate, SyncToAltAz** (#2214; passed in the TeSeek HM-17 ConformU run of 2026-12-13 and rig-checked on it in the 7.0 run, #3450): on OnStepX `TrackingRates` are sidereal, lunar, solar and King (`:TQ#`/`:TL#`/`:TS#`/`:TK#`; `TrackingRate` reads the `:GU#` rate letter, or the last known rate while tracking compensation hides it, or while the known rate is King and the frame shows no letter (OnStepX never sends the King letter; a `:GT#` read confirms it: the slow tick's, or a rate offset setter's); `DriverException` before the first `:GU#` answer; a rate change zeroes a non-zero rate offset), and turning Tracking on uses `:Te#` so a lunar, solar or King rate is kept. `RightAscensionRate` and `DeclinationRate` are settable on OnStepX 10.30d and later (`:SXTR`/`:SXTD`, #3815; the firmware applies a write at once from OnStepX `79d8e42de` on, so `CanSetRightAscensionRate` and `CanSetDeclinationRate` are true there, a write is refused beyond the firmware's +/-1800 arcsec per sidereal second, and the getters read 0 and the setters refuse while the rate is not sidereal; a setter confirms the rate with `:GT#` first, so a King set at the handset is refused too, once the mount tracks: `:GT#` answers 0 before that and the write goes out) and read-only before it (10.30c and older, OnStep 4.x, an unreadable version; `CanSet*Rate` false, #3614): there the getters report the mount's own offsets (`:GXTR#`/`:GXTD#`, 0 unless `TrackingRate` is sidereal) and a client cannot set an offset, because OnStepX before 10.30d eased a small offset in over several seconds. While an offset runs on 10.30d and later `RightAscension` and `Declination` follow a model of the commanded rate between polls (decision 0010). `GuideRate` is the mount's pulse-guide rate (`:GX90#`, both firmwares), and an error when the mount does not report it; `CanSetGuideRates` stays false. `SyncToAltAz` converts to RA/Dec and syncs, also while tracking. OnStep 4.x keeps sidereal only and no rate offsets (see `.github/instructions/onstep.instructions.md`).
- **Focuser** (#2223; validated on a DIY OnStepX controller, #3494, see the Focuser section): add an **OnStep** device of type Focuser and pick the focuser number (1-6) on the controller. It shares the telescope's link (the same serial port or network address; one link per controller, whichever device connects first), and each device connects and disconnects on its own; a lost link reaches both. OnStepX only: OnStep 4.x is refused with "requires OnStepX firmware", and a focuser the firmware does not have with "OnStepX reports no focuser N". `Position` and `MaxStep` count steps from the focuser's minimum, `StepSize` is the firmware's microns per step, `Temperature` is the focuser's probe (not implemented without one), and temperature compensation is offered only with a probe. Only the addressed `:F<n>...#` commands are sent, so the controller's active focuser (used by the handset and the OnStepX web page) is never changed (see `.github/instructions/onstep.instructions.md`).
- **Rotator** (#2221; validated on a DIY OnStepX controller, #3494, see the Rotator section): add an **OnStep** device of type Rotator. It shares the telescope's link like the focuser, and connects and disconnects on its own. OnStepX only: OnStep 4.x is refused with "requires OnStepX firmware", and a controller built without a rotator (`:GX98#` not `R` or `D`) with "OnStepX reports no rotator". `MechanicalPosition` is the firmware's angle (`:rG#`, whole arcminutes) in 0-360, a move goes to the angle inside the firmware's travel (`:rI#`/`:rM#`) and a target outside it is refused with `InvalidValue`, `IsMoving` follows the polled `:rT#`, `StepSize` is `:rD#`, and `Sync` keeps its offset across restarts like the other rotators (decision 0008). A move while the firmware's derotation is on is refused with `InvalidOperation`; the driver never turns derotation on or off. `Reverse` is the driver's own (IRotatorV4 requires `CanReverse` true; the firmware's `:rR#` reverses only its derotator): it mirrors the angle and is kept until the service restarts (see `.github/instructions/onstep.instructions.md`).
- **Switch** (#2222; validated on a DIY OnStepX controller, #3494, see the Switch section): add an **OnStep** device of type Switch. It shares the telescope's link like the focuser and the rotator, and connects and disconnects on its own. OnStepX only (OnStep 4.x is refused with "requires OnStepX firmware"). At each connect it reads the controller's auxiliary feature slots (`:GXY0#`, `:GXY<n>#`): switch ids 0..N-1 are the included slots in slot order, under the firmware's names. An on/off output is a 0/1 switch, a PWM output 0-255, a dew heater a 0/1 enable; intervalometers and hidden switches are left out, and a controller with none of the three is refused. Values are polled (`:GXX<n>#`, the first field only; power telemetry is not read), so a change in the OnStepX web page shows in the client. Every switch is writable (`:SXX<n>,V<v>#`); a value outside its range is refused with `InvalidValue` before anything is sent, and none is async (see `.github/instructions/onstep.instructions.md`).
- **ConformU**: the TeSeek HM-17 reports and the DIY OnStepX controller USB report above are the OnStep telescope validation (arm64, ConformU 4.6.0-rc.1). PulseGuide ±9 East-West movement occasionally lands 1-2 residual issues right at the 0.07 s tolerance boundary on older runs — documented in `.github/instructions/onstep.instructions.md` as inherent hardware noise, root-caused via 4 independent tests, not a driver bug — accepted rather than chased with a tolerance/behavior change.

</details>

### Rainbow Astro

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| RST-135E | USB/Serial | ✓ | [ConformU Validation](AlpacaCore/conformu/RainbowAstro/RST-135E/) |

<details>
<summary><strong>Rainbow Astro Driver Notes</strong></summary>

- **Protocol**: the Rainbow protocol of the HUBO-i controller, from our own summary in `AlpacaCore/external/RainbowAstro/RST-protocol.md` (written from the vendor's ASCOM driver V2.1.2 and protocol documents 191217 and 200629, with INDI and INDIGO as a cross-check); no vendor SDK.
- **Models**: RST-135, RST-135E, RST-150H, RST-300, RST-400, RST-1500, RST-2000F and MC700GEII (home sensor, Find Home) and MC200GE, MC300GE, MC500GE, MC700GE and MC1300GE, all German polar. The model is picked in the web UI form, because the mount does not report it. Only the RST-135E is validated.
- **Connection**: USB serial through the mount's FTDI adapter at 115200 8N1, or the mount's WiFi access point (default `192.168.5.1:7100`, one client at a time). Auto-Detect checks FTDI USB serial ports for the firmware version and otherwise tries the access point. Firmware older than 200625 is refused at Connect.
- **Tested model (RST-135E)**: firmware 260319, USB, bare mount, ConformU 4.5.3 (build 56334) run from a macOS client against the server over the network, 2026-12-21: 0 errors, 0 issues, 0 configuration alerts, every member inside its target time. WiFi is not validated.
- **Pulse guide tolerance**: the report ran with ConformU's "Pulse guide movement tolerance" at **2** arc-seconds instead of the default 1. The mount reports RA in 0.1 s steps (`:GR#`, no finer source exists), and at 1 arc-second ConformU's RA tolerance is 0.07 s, smaller than one step, so a check whose motion was right could fail on rounding. At 2 the RA tolerance is 0.13 s. Every value in the report is the mount's own reading.
- **Start above the horizon**: the RST home and default park position is Alt 0, Az 270 (the equator, six hours west), where the mount can read a fraction of an arc-second below the horizon, and ConformU fails any negative Altitude. Move the mount 20 to 30 degrees up before a ConformU run.
- **SideOfPier**: mechanical, from the Dec axis angle (`:CY#`) and its offset (`:CG3#`); North and South guiding pick the Dec motor direction from the side. A mount that does not report the angle gets both predicted from the hour angle, with a warning once per connection.
- **Site elevation**: the mount stores none; set the **Site Elevation (m)** field in the device form.
- **Lost USB link**: if the USB adapter drops off (seen once on the RST-135E, a second after a Dec motor start, likely a power or interference glitch), the driver reports `Connected` false and the client reconnects; the driver does not reconnect by itself ([decision 0009](docs/decisions/0009-link-loss-and-relink-policy.md)).

</details>

### Sky-Watcher (EQMOD direct)

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| Wave 100i | USB, Wi-Fi | ✓ | [ConformU Validation](AlpacaCore/conformu/Sky-Watcher/Wave%20100i/) |
| EQM-35 Pro | USB | ✓ | [ConformU Validation](AlpacaCore/conformu/Sky-Watcher/EQM-35%20Pro/) |

<details>
<summary><strong>Sky-Watcher (EQMOD direct) Driver Notes</strong></summary>

- **Protocol**: Sky-Watcher Motor Controller Command Set (see `AlpacaCore/external/SynScan/SkyWatcher_Motor_Controller_Command_Set.md`) — talks directly to the mount's motor board, no hand controller or SynScan app required. Distinct from the `synscan` hand-controller driver.
- **Connection**: USB (the mount's own USB port, an STM32 CDC-ACM virtual COM port at `/dev/ttyACM*`) or the mount's built-in Wi-Fi (UDP port 11880, AP address 192.168.4.1). `connectionType: "auto"` scans serial ports first (including `/dev/ttyACM0`–`9`), then runs Wi-Fi discovery (AP probe + UDP broadcast). Each candidate port is probed at 9600 and then 115200 (an EQ board's built-in USB port answers only at 115200), so a Prolific/FTDI/CH340-class port with nothing Sky-Watcher on it costs about 3.3 s per scan (up to roughly 4.4 s, since the read loops check their deadline only between reads); budget several seconds per such adapter before Wi-Fi discovery even starts.
- **Site required**: The motor controller stores no site or time. Set Site Latitude/Longitude in the device config (or via the Alpaca setters). Since #1474 the driver connects without them, but every member that depends on the site (RA/Dec, Alt/Az, SiderealTime, SideOfPier, slews, syncs, Tracking on, MoveAxis, PulseGuide, the rate offsets) throws `InvalidOperation` until both latitude and longitude are set, and each site getter throws until its own value is set (decision 0019). `Park` and the no-indexer `FindHome` work without a site (they move by mechanical counts); with goto backlash compensation on, the RA axis is not compensated until the site is known, because its approach side follows the hemisphere. **Time**: `UTCDate`, `SiderealTime` and pointing read one clock (decision 0001, #1472); on an NTP-synced host a `UTCDate` write is refused with `PropertyNotImplemented`. Since #444 a site value written through the setters is also learned into the device's `registered_devices.json` entry (`learnSiteFromClient`, on by default), so a device fixed that way stays fixed across a restart; with `learnSiteFromClient` off the setters satisfy it for the session only and the device config is the durable fix. Before #1474 the driver refused the connect itself (#274).
- **Motion limits (soft)**: Optional per-device `minAltitudeDeg` (degrees above the horizon) and `meridianLimitMinutes` (minutes past the meridian), both off unless set (blank in the web UI, absent or `null` in the config). A `SlewToCoordinatesAsync`/`SlewToTargetAsync` (the HTTP layer serves the synchronous forms through the async calls, so the same altitude floor check applies) whose target sits below the altitude floor is refused with `InvalidOperation` naming the Minimum altitude limit setting (a right ascension or declination outside its own range is `InvalidValue`). Park, FindHome, MoveAxis and Sync are exempt from that check. While a limit is set, a live guard watches MoveAxis (every 250 ms) and tracking (every 2 s) and stops both the moment the motion carries the tube from above the floor to below it, or the counterweight from inside the meridian limit to past it; motion that starts outside a limit is not stopped, so the mount can always be driven back, and gotos, Park and FindHome are not watched. These are soft limits from the computed pointing: set the floor at least 3 degrees above the real clearance of the tube and tripod. ConformU runs with both limits off, because it slews to arbitrary targets by design.
- **Goto backlash compensation**: Optional per-axis `backlashStepsRA`/`backlashStepsDec` (microsteps, 0-100000) with `backlashEnabledRA`/`backlashEnabledDec`, all off and 0 unless set (web UI fields). Every compensated goto finishes from the same side: RA in the tracking direction, Dec in increasing counts. A goto that would arrive from the other side goes that many microsteps past the target, then comes back onto it in a slow final leg at a speed derived from the board's `:s` worm count and `:a`. The position register is never rewritten, so the reported position stays within one gear gap of the shaft. The final leg runs while tracking is stopped, so its time shows up as a small RA lag at landing. Gotos only: guide pulses, MoveAxis and the rate properties are not compensated, because autoguiders measure backlash themselves. A board that reports no worm count (Wave 100i, EQ-AL55i) is left uncompensated. Hardware-free coverage only; no bench run yet.
- **Pointing math**: All in the driver — axis counts to RA/Dec via CPR read at connect, LST computed host-side, GEM-style pier-side branches, sidereal tracking via computed step periods. Sync uses the controller's native set-position command. Pulse guiding adjusts the RA step period in place while tracking (the axis never stops); Dec pulses are software-timed speed-mode nudges. Park and MoveAxis(0) are asynchronous initiators.
- **Tested model**: Wave 100i, motor board firmware 3.58 (mount code 0x44; the board reports `=033A44`, which is firmware major/minor plus the mount identity byte, not a three-part version), on Linux arm64 (USB).
- **Tested model (EQ class)**: EQM-35 Pro, motor board firmware 3.39 (mount code 0x32), over the mount's built-in USB port (soldered Prolific PL2303, 115200 baud), on Linux arm64 (Raspberry Pi 5, ConformU run on the Pi against localhost, chrony-disciplined clock). ConformU 4.5.1 (2026-10-26, `stable/5.0` with the #1660 fix: CanSlew true, synchronous SlewToCoordinates/SlewToTarget served): 0 errors, 0 issues, all members within target response times, motion limits off (`Linux-arm64-direct.txt`). The run before that, ConformU 4.5.2 (2026-10-22, the #1472/#1474 build: one time source and connect without a site, motor board reporting firmware 3.47, NTP-synced host so the optional `UTCDate` write answered `PropertyNotImplemented`): 0 errors, 0 issues, 0 timing violations on the full suite including the physically measured pulse-guide, rate-offset, sync and slew checks, motion limits off (its log was replaced by the 2026-10-26 one). The run on 2026-12-28, ConformU 4.6.0-rc.1 (build 56430) over the built-in USB serial port on `stable/7.0` at `6f9910d02` (package 7.0.0~beta6; motor board reporting firmware 3.47), also passed clean: 0 errors, 0 warnings, 0 issues and no timing misses (`Linux-arm64-direct-serial.txt`; its site values and the values derived from the site are redacted). It replaced the 2026-12-24 run on 7.0.0-beta.5 (`f2b060370`), which also passed clean, and that one replaced the 2026-12-05 run on 6.0.0-beta.8 (tag `v6.0.0-beta.8`, `8bfe5b2a4`), which also passed clean, and that one replaced the 2026-11-30 run on 6.0.0-beta.7 (`abc0089c4`), which also passed clean, and that one replaced the 2026-10-24 ConformU 4.5.1 run on the build that moves the state getters off device I/O (#1530), which also passed clean. The run before that, ConformU 4.5.1 on 2026-10-11 with the #1019 landing fix, also passed clean; every slew landed within 1" of RA. 5.0.0-beta.1 without the fix failed `SlewToTargetAsync` at 17.0" (#1019). The `minAltitudeDeg` 10 report (`Linux-arm64-direct-minalt10.txt`) is from the 2026-10-07 run on the build with the live limit guard and was not re-run. The committed log has the site values and the values derived from the site (sidereal time, RA, Alt/Az, local-time stamps) redacted. Goto landing and the post-slew tracking restart are verified against the controller (stopped AND stationary; restart rate-checked, except where the sample window cannot resolve the expected rate, which is logged) and the goto aim-ahead uses per-session measured goto overhead and restart latency, seeded from the Wave constants; a goto that lands ahead of the sky is held, axis stopped, until the sky arrives, so an overestimated goto time no longer stays as an RA offset (#1019). The same mount also connects, and is found by auto-detect, over an EQDIR cable (FTDI FT232R) at 9600 baud rather than 115200 (2026-09-21, Raspberry Pi 3 Model B). With an explicit serial device, set `baudRate` to 9600 (the default); the built-in Prolific port needs 115200. No ConformU result is claimed for the EQDIR path.
- **AutoHome**: FindHome runs the SynScan-style AutoHome procedure using the mount's home index sensors, re-anchoring the position counters to the physical home mark regardless of the power-on position. Requires the home-index feature bit (Wave 100i reports it on both axes). On a board without that bit (EQM-35 Pro, feature word 0x7000) FindHome instead slews to the power-on count-frame home (counts 0x800000 on both axes) and reports AtHome only if both axes land there; it does not re-anchor to a physical mark.
- **Do not mix the hand controller and this driver on one power cycle**: when the tested SynScan V4 hand controller (firmware 04.28.00) started up, it rewrote the motor board's Dec position counter. On an EQM-35 Pro the Dec counter went from `0x800000` to `0xA32800` (+90 deg) with the mount untouched, while RA stayed at `0x800000`. This driver treats `0x800000` as home, so afterwards it reports the mount 90 deg out in Dec (Declination 0 with the mount at home), and `FindHome`, which slews to `0x800000`, would drive Dec 90 deg away from home. Unplug the hand controller and power-cycle the motor board with the mount at home before connecting this driver.
- **Tracking**: Sidereal, Lunar, and Solar drive rates, plus RA/Dec tracking rate offsets (comet/satellite tracking) at the Sidereal drive rate. Declination rates below the motor controller's ~0.26 arcsec/s slow-mode floor are produced by duty-cycling. The measured rate-offset tests are in the EQM-35 Pro report (ConformU 4.5.1); the linked Wave 100i reports predate the feature and are tracked for refresh in [#504](https://github.com/open-astro/AlpacaBridge/issues/504).
- **ConformU**: Wave 100i: 4.5.0 — 0 errors, 0 issues, 0 timing violations on BOTH transports (USB serial and Wi-Fi UDP; Raspberry Pi CM4, mount AP) on the same final build, including the physically measured pulse-guide, sync-return, and slew-accuracy checks. The RA/Dec tracking-rate offsets were validated afterwards on the Wave 100i over USB (ConformU 4.5.0, 2026-08-25): 0 errors, 0 issues, all 32 measured offset-rate checks within tolerance; that run's only marks were two 0.10x s FAST readings on constant `Can*` getters caused by the dev-VM network path (ConformU now runs on the SBC over localhost, see `/conformu`), so the linked logs remain the earlier full-suite reports. When connecting over the mount's Wi-Fi AP from a single-radio SBC, disable any hotspot sharing that radio (dual-role AP+client causes link flapping and UDP loss).

</details>

### Sky-Watcher (SynScan hand controller)

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| Sky-Watcher EQM-35 Pro | USB/Serial (hand controller) | ✓ | [ConformU Validation](AlpacaCore/conformu/Sky-Watcher/EQM-35%20Pro/) |
| Sky-Watcher HEQ5 PRO | USB/Serial (hand controller) | ✓ | [ConformU Validation](AlpacaCore/conformu/Sky-Watcher/HEQ5%20PRO/) |

<details>
<summary><strong>SynScan Driver Notes</strong></summary>

- **Protocol**: Sky-Watcher SynScan V3/V4 protocol
- **Tested model**: EQM-35 Pro on a SynScan V4 hand controller (HC 06.03.00, database 04.28), Raspberry Pi 5. `Linux-arm64-synscan.txt` is ConformU 4.6.0-rc.1 on a `stable/7.0` build with the AbortSlew restore (#4196), GOTO start (#4192) and status poll (#4213) fixes (package 7.0.0~beta6, bare mount, 2026-12-28): 0 errors, 0 warnings, 0 issues, no timing misses; `AbortSlew` took 0.703 s and the slowest `MoveAxis` stop 0.596 s. Without the #4213 fix the same build had one timing miss in each of two runs: a `MoveAxis Secondary 0` of 1.67 s, sent directly after an RA jog stop, waited behind a status poll that the handset did not answer. In a short test of that case (RA jog at 4 deg/s, stop, then a Dec stop at once) 10 of 14 commands were late before the fix and none of 49 after it. The 6.0 run (`e9b27d270`, package 6.0.0~beta8, 2026-12-05, with the #3202 and #3224 fixes) was clean with `AbortSlew` at 0.830 s; 6.0.0-beta.8 itself had two timing misses (`AbortSlew` 1.837 s and a `MoveAxis Secondary 0` of 1.744 s). The site, the values that follow from it and the local time are redacted in the report.
- **Connection**: USB/Serial via hand controller (tested). With `connectionType: "auto"`, the configured mount index selects a handset in scan order, regardless of which handset replies first.
- **Auto-detection** checks matching names in `/dev/serial/by-id/` first, including Prolific, FTDI, CP210x and generic USB-serial adapters. It then checks all matching numbered `/dev/ttyUSB` ports followed by `/dev/ttyACM` ports, in numeric order within each group. The driver sends echo and firmware queries to free ports in parallel and counts each port once.
- **Hand controller setup**: the driver reads pointing and `SideOfPier` from the hand controller's own model, so set the handset's date, time, time zone and site correctly, and power the mount on at its home position (counterweight bar down, pointing at the pole). On an EQM-35 Pro at a southern site with a wrong handset date, time and site and a board powered on away from home, `SideOfPier` read `pierWest` on both sides of the meridian. With the handset set up correctly, the same driver passed ConformU's SideOfPier checks (issue #243).
- **If the handset stops answering** (connect fails the echo test, or every query times out): the SBC powers the handset over its USB cable, so power-cycling the mount with the USB still plugged in does not restart it. Unplug the handset's USB from the SBC, power-cycle the mount, bring the handset to its main screen, wait 30 s, then plug the USB back in (issue #881).
- **Sky-Watcher HEQ5 PRO Firmware**: Hand controller firmware 4.42.00, motor controller firmware 3.46
- **Park position**: the SynScan protocol has no park command, so `Park` is a GoTo. It goes to the `SetPark` position when one was set since the server started. Otherwise it goes to a default, computed at each Park: Az 0, Alt 0 (level, pointing north) on an Alt-Az mount, and 0.5 degrees from the visible celestial pole with the counterweights down on an equatorial mount or a mount whose alignment the handset does not report. With no site known, the hemisphere is unknown, so Park parks at the current position and logs a warning (#3204). On an equatorial mount a `SetPark` position closer than 0.5 degrees to the pole also parks 0.5 degrees from it, because a handset can drive away from the pole on a GoTo to it (seen on the EQM-35 Pro, #4173).
- **GoTo near the pole**: a slew to a target closer than 0.25 degrees to a celestial pole is refused with `InvalidValue` and the mount does not move, for the same reason (#4185). An Alt-Az mount is not affected.
- **Pulse guiding**: Software-timed variable-rate slew (SynScan has no hardware pulse guide command). A variable-rate slew is the motor's own speed and replaces tracking on the handset, so an RA pulse runs the motor westward at the sidereal rate plus or minus the guide rate and, while tracking, ends with the tracking command, which resumes sidereal without a stop; a Dec pulse moves at the guide rate and stops. The westward direction code follows the site's hemisphere (measured south of the equator on the EQM-35 Pro; taken from INDI's SynScan driver for the north).
- **AZ-EQ mounts (model IDs 5/6, not hardware-validated)**: with the device's Alignment Mode setting at `altaz` or `equatorial`, `AlignmentMode`, the tracking mode (1 for Alt-Az; 2 for equatorial in either hemisphere, since 3 is PEC mode in the SynScan protocol) and the park position follow the setting. This is covered by unit tests on the fake mount only; there is no ConformU run on an AZ-EQ mount yet. Unset (`auto`) keeps today's behaviour: `AlignmentMode` and `Tracking=true` throw `DriverException`, because the hand controller does not report the active geometry.
- **ConformU**: HEQ5 PRO validated with ConformU 4.3.0 — 0 errors, 0 issues (pulse guide tested across N/S/E/W at declinations -9, +9, -3, +3).
- **Sky-Watcher EQM-35 Pro**: hand controller firmware HC 06.03.00 (its database version, 04.28, is what older notes called firmware), bare mount on Linux arm64 (Raspberry Pi 5, ConformU run on the Pi against localhost). ConformU 4.5.1 (2026-10-13, the #1081 build): 0 errors, 0 issues, 0 timing violations; the RA landing was 0.45" and Dec 0.1" from target. Before #1081 the same handset failed the RA landings by 10-159" (#1030: the once-a-second RA readback sawtooth, and RA moves that ran the motor the wrong way). Site coordinates in the report are rounded to whole degrees.

</details>

### ZWO

| Model Series | Connection | Linux<br>(arm64) | Status |
|--------------|------------|------------------|--------|
| AM3 | USB/Serial, Wi-Fi | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/AM3/) |
| AM3N | USB/Serial, Wi-Fi |  | connects; not ConformU validated |
| AM5 | USB/Serial, Wi-Fi | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/AM5/) |
| AM5N | USB/Serial, Wi-Fi | ✓ | [ConformU Validation](AlpacaCore/conformu/ZWO/AM5N/) |
| AM7 | USB/Serial, Wi-Fi |  | pending arm64 re-validation |

<details>
<summary><strong>ZWO Telescope (ASI Mount) Driver Notes</strong></summary>

- **Protocol**: ZWO Mount Serial Communication Protocol (see `AlpacaCore/external/ZWO/AM/ZWO_Mount_Protocol.md`)
- **Connection**: Serial over USB, network (TCP), or **auto-detect**. **Tested and working with USB and WiFi**. PulseGuide and slew behavior validated over both USB and WiFi; timing tuned for high-latency (WiFi) connections. `connectionType: auto` probes USB serial ports and then the mount's WiFi AP (`192.168.4.1:4030`) at connect time, and connects to the first mount that answers, serial before WiFi. The serial scan checks `/dev/serial/by-id/` names containing `ZWO` first, then every numbered `/dev/ttyUSB` and `/dev/ttyACM` port whose USB vendor ID is ZWO's (`03c3`), probing them in parallel and each port once. The AM5 tested reports the placeholder USB serial number `123456`; if other units do too, udev gives only one of two AM5s a by-id name, and the other is found on its raw port. A fresh connection must return a `:GVP#` model and a valid twelve-hex mount serial before enabling writes or reporting Connected; the serial is what refuses a foreign device. An unlisted model connects as `ZWO Telescope` with a warning quoting it, and is unvalidated. Firmware must support the serial query, which has been checked on AM5 firmware 1.8.6 and 1.8.8; the paired #1523 reports below qualified 1.8.8 (the #2113 6.0 runs did not read the firmware).
- **Duplicate-mount protection** (#1523): a process-wide serial claim refuses the connection when a sibling holds the same mount and either entry uses Auto, including USB/WiFi aliases and simultaneous connects. A duplicate Auto candidate fails that attempt; it does not select another mount. Release the owner's connection before retrying. Two explicitly configured entries retain the existing policy and can still target one mount; use distinct endpoints for distinct mounts. The serial is runtime-only, not persisted or used as the ASCOM UniqueID. Fresh USB and handset WiFi serials matched on AM5 firmware 1.8.6 and after this unit's update to 1.8.8. Factory uniqueness across two units, stability across other firmware updates and other model/firmware combinations remain unverified.
- **Tested firmware**: Earlier testing covered ZWO **firmware 1.8.8\***; the AM5 telemetry baseline used **1.8.6**, and the paired verified-identity reports used independently read mount firmware **1.8.8**. The user updated the HC too; its exact revision was not independently read. The #1681 USB refresh did not re-query firmware. The AM5 results do not requalify other models or firmware versions.
- **AM5 telemetry baseline validated** (ConformU 4.5.2, firmware 1.8.6, Linux arm64, 2026-10-22): earlier separate USB and native handset Wi-Fi runs on the identical final-code binary each passed with 0 errors, 0 warnings, 0 issues and 0 timing issues (production build `e1e6899b`, code unchanged through `d0a21ae3`). Both bare-mount runs cover the telemetry and subsequent review fixes (#1432, #1433); USB used the mount's serial device, while Wi-Fi used the Pi's USB Wi-Fi dongle with the mount's USB cable physically disconnected. ConformU ran on localhost. Separate 40 s and queued 5 s guide checks retained Connected and resumed telemetry; 1,000 stationary CanSetPark HTTP reads took at most 3.82 ms. One earlier review run had an unexplained 0.776 s CanSetPark timing outlier, retained in the PR evidence rather than counted as clean qualification. Separate stationary tests over a local TCP-to-serial proxy on `a6124fe2` verified faulted getter/write refusal, safety-stop traffic, recovery before loss, the 30 s loss bound, positive TCP-close loss and explicit reconnect without motion replay.
- **Earlier AM5 USB transport-isolation validation** (#1524, ConformU 4.5.2.56139, Linux arm64, 2026-10-22): USB passed with 0 errors, 0 warnings, 0 issues and 0 timing violations on a bare Raspberry Pi 4 rig. The tested source snapshot matched `43cb9f23`; the firmware revision was not re-queried. This validated single-AM5 USB compatibility, not two physical mounts. Native Wi-Fi refused the TCP connection during that follow-up; it added no Wi-Fi qualification.
- **Earlier AM5 verified-identity USB and WiFi validation** (#1523, ConformU 4.5.2.56139, firmware 1.8.8, Linux arm64, 2026-10-23): both reports passed with 0 errors, warnings, issues and timing violations on a bare Raspberry Pi 4, using the same unchanged binary built from signed conflict resolution `d23a70cb`. The reports and their 624-input manifest/binary provenance remain in git history before the #1522 refresh. Three extra reconnect cycles passed on each transport, as did a first USB driver connection after a user-confirmed power cycle. Separate stationary checks passed both USB/WiFi duplicate orders, owner retention and retry after release, with zero non-read commands. This qualifies one AM5 only, not two physical mounts or other model/firmware combinations.
- **Earlier AM5 clock-adoption USB and WiFi validation** (#1522, ConformU 4.5.2.56139, firmware 1.8.8, OPi6 Linux arm64): both reports passed with 0 errors, warnings, issues and timing violations on the same bare AM5 and binary from `8e1afe7c`. All 608 source/build/test inputs and the binary hash matched after both runs (not an SDK-inclusive manifest). WiFi used a separate USB radio and a mount TCP/4030-only policy route; ConformU used localhost. Focused USB UTC checks passed with synchronization disabled/enabled. The reports remain in git history before the #1536 refresh. This does not qualify other models/firmware, two physical mounts or actual host clock-step handling.
- **AM5 held-endpoint protection USB and WiFi validation** (#1536, ConformU 4.5.3.56334, firmware 1.8.8, OPi6 Linux arm64, 2026-10-24): the earlier USB report (in git history before the #1681 refresh) and native handset WiFi report (in git history before the #2113 refresh) each passed with 0 errors, warnings, issues and timing violations on the same bare AM5 and unchanged server binary (SHA-256 `1ecded2fee0dac384f6905bfead77fc4d1ec3947c17dd4f6aeaed6d4b160b5c8`; production/test tree `0c719acc0c3a6935c00b8797c6492c3486c732d7`). Passing WiFi used the onboard radio with its concurrent hotspot temporarily stopped, not the USB dongle. ConformU ran locally; both privacy-reviewed reports preserve 422 rows and 103 timing measurements. Private-log audits found no communication, identity, GOTO or time-sync faults. Separate stationary checks verified six held-endpoint skips without extra TCP SYNs, owner retention and retry after release. Passing-run cleanup confirmed home, tracking off and disconnect. The original hotspot was restored after a targeted WiFi service recovery; temporary networking was removed and the installed service/configuration remained unchanged. USB-dongle repeats had timing misses and association loss, also seen with unmodified upstream and the previously qualified #1582 binary; their cause remains unresolved. This qualifies one AM5 on these passing paths, not two physical mounts, the dongle path or concurrent hotspot/client operation.
- **AM5 faulted-read and Park follow-up USB validation** (#1681, OPi6 Linux arm64, 2026-10-28): that run's USB report (in git history before the #2113 refresh) validates source `c03ff42d781ba8ef56e1c0cd68e81fcc775f2ddd`, server SHA-256 `88efa44279ab5bff92238071f00cf92d42abd79e3197437d7c50ddc366543a2b`, over USB serial at 9600 baud. The server and local ConformU ran on three CPU cores. Focused checks covered four guide directions, rate reads, both manual-axis stops, slew/abort, Park/Unpark and three reconnects. Park completion was first reproduced with a fake, then fixed and verified on this AM5 when `:Gps=2` arrived without the `:GU` stopped flag. Fault injection and exact loss deadlines remain fake evidence. Final cleanup verified home, stationary and tracking off, restored site/rate settings, disconnected and stopped the isolated server. Firmware was not re-queried; this run adds no WiFi qualification.
- **AM5 6.0 validation, USB and handset Wi-Fi** (#2113, ConformU 4.6.0-rc.1 build 56430, OPi6 Armbian trixie arm64, 2026-11-28): the USB and Wi-Fi reports (in git history before the #3448 refresh) each passed with 0 errors, 0 warnings, 0 issues and 0 timing violations on a bare AM5, running the `v6.0.0-beta.6` release `.deb` (`stable/6.0` at `c40c1b4b9`) over localhost; the mount firmware was not read in this run. The Wi-Fi run reached the handset AP through a USB Wi-Fi adapter in its own network namespace, because the AP's 192.168.4.0/24 overlaps the rig's LAN. Hardware checks on the same build: an entry with an empty `connectionType` auto-detected the mount on USB (#508; the Wi-Fi fallback to 192.168.4.1 was not exercised, that address being the LAN gateway on this rig); Park sent `:Td#` then `:hP#` and parked from off-park with tracking on (#2097); with USB and Wi-Fi entries both connected, a USB cable pull dropped only the USB entry within a second, and taking the Wi-Fi link down latched the Wi-Fi entry's fault after three failed polls and lost its link 30 s later, the USB entry staying connected both times (#1524); a USB reconnect discarded the entry's client UTCDate anchor and re-synced the mount to host time (#1522); AbortSlew during a pulse sent `:Q#` and ended the pulse with no later `:Mg`, a pulse sent right after a stop ran, a Sync during a pulse ended it with no later `:Mg` (#2093), and a redundant `Connected=true` left the running pulse to finish (#2095). A second AM mount for the different-serial refusal (#1523, #1581) was not available.
- **AM5 7.0 validation, USB and handset Wi-Fi** (#3448, ConformU 4.6.0-rc.1 build 56430, OPi6 Armbian trixie arm64, 2026-12-15): the [USB](AlpacaCore/conformu/ZWO/AM5/Linux-arm64-usb.txt) and [Wi-Fi](AlpacaCore/conformu/ZWO/AM5/Linux-arm64-wifi.txt) reports each passed with 0 errors, 0 warnings, 0 issues and 0 timing violations on a bare AM5, running a `.deb` built from `stable/7.0` at `13c2b53c8` (`/management/v1/buildinfo`: commit `13c2b53c8`, not dirty) over localhost; the mount firmware was not read. Wi-Fi went through a USB Wi-Fi adapter in its own network namespace, as in #2113. Hardware checks on the same build, all passed: a raw `CommandBlind`, `CommandBool` or `CommandString` carrying `:MS#` or `:Me#` is refused (1035) while `:GVP#` answers, and with "Allow raw motion commands" on, `:Me#` moves the mount; MoveAxis stopped 10.7 s after the last client request, while a GoTo kept slewing through 14 s of client silence and landed; PulseGuide is refused during a GoTo, Park, FindHome and MoveAxis; GoTo, Park and FindHome reported done when the mount arrived (two GoTos of different lengths, 14.7 s and 24.3 s, within 4" of target); jogging both axes and releasing left Tracking on or off as it was; a client UTCDate write moved SiderealTime by +1.003 h and went out as the GoTo's `:SMTI` time until a reconnect wrote the host time again; GuideRate setters refuse a negative rate and 1.0 deg/s (1025).
- **AM5N validated** (ConformU 4.4.0, Linux arm64, USB): 0 errors, 0 issues, 0 timing issues. Park requires the mount to have been homed; the driver infers park completion from a stationary mount when :hP does not physically move it. Setting Tracking=true while parked throws `InvalidWhileParked`. The park-state cache in the poll thread is left un-pinned during active parks so the completion inference is not defeated.
- **WiFi characteristics**: the same driver connects over the mount's WiFi AP (`192.168.4.1:4030`) with auto-detect. Earlier WiFi testing recorded some STANDARD (1.0 s) members at ~1.03–1.09 s; those historical results are not a blanket limitation. The paired AM5 firmware 1.8.8 USB and native handset WiFi verified-identity runs above both passed ConformU with no timing violations. Other models and firmware versions need their own qualification.

</details>

[↑ Back to top](#alpacabridge-supported-drivers)
