# ConformU Test Results
<img src="../../docs/image/ab.png" alt="AlpacaBridge logo" width="420">

This folder contains ConformU test results for AlpacaCore drivers.

## Overview

ConformU (ASCOM Universal Device Conformance Checker) is used to verify that AlpacaCore drivers comply with the ASCOM Alpaca API specification. All drivers listed in [SUPPORTED-DRIVERS.md](../../SUPPORTED-DRIVERS.md) have been tested and verified using ConformU.

## Structure

Test results are organized by vendor/driver:
- Each subdirectory contains ConformU test output files for a specific driver
- Files are named `Linux-arm64.txt` (or `Linux-arm64-<transport>.txt` for drivers tested over multiple connection types, e.g. USB vs Wi-Fi). Sky-Watcher reports, which two drivers share, put the driver first: `Linux-arm64-<synscan|direct>[-<transport>].txt`; SUPPORTED-DRIVERS.md lists them under `### Sky-Watcher (SynScan hand controller)` and `### Sky-Watcher (EQMOD direct)`
- OnStep is open-source firmware, so many OnStep controllers are DIY builds with no maker or model. A commercial OnStep product keeps `<Maker> <Model>` (`OnStep/TeSeek HM-17/`). A DIY controller is named `OnStep/DIY <Firmware> <Pinmap> <MCU>[ <DeviceType>]`: `<Firmware>` is `OnStepX` or `OnStep4`, `<Pinmap>` is the exact `PINMAP` name from the build's Config.h, and `<MCU>` the chip (some pinmaps take more than one). The device type is added for a focuser, rotator or switch report (`OnStep/DIY OnStepX CNC3 ESP32 Focuser/`). Motor drivers, gearing and the firmware point release go in SUPPORTED-DRIVERS.md, not the path, and a newer run of the same build class replaces the report
- AlpacaBridge is arm64-only; amd64/x64 ConformU reports are no longer produced or retained
- A report against a test double belongs under a `Fake` folder and its first line starts `FAKE REPORT:`; `scripts/check_conformu_reports.py` requires both. The `ConformU fake Sky-Watcher` workflow (`.github/workflows/conformu-fake.yml`, `scripts/run_fake_conformu.sh`; it runs on PRs that touch its `paths:`, nightly and on demand) makes one per `run` row of `scripts/conformu_fake_runs.tsv` (one matrix job per row) as a CI artifact, and a copy is committed at the row's report path: `<Vendor>/Fake/Fake-<deviceType>-<fakeStem>-Linux-arm64.txt`, except the first one, `Sky-Watcher/Fake/Fake-Linux-arm64.txt`. It is never hardware validation

## Current Test Results

One folder per vendor, one subfolder per tested model. See [SUPPORTED-DRIVERS.md](../../SUPPORTED-DRIVERS.md) for the device type, connection, firmware, and ConformU version behind each report.

- **Altair** - ALTAIR178M3, ALTAIR662M2 cameras (ToupTek OEM, served by the ToupTek camera driver over the Altair SDK)
- **Astroasis** - Oasis Focuser
- **Celestron** - Focus Motor 94155-A for SCT and EdgeHD (focuser, its own USB port; ConformU run from a Windows x64 client against AlpacaBridge on arm64); CGX-L telescope (NexStar hand controller); CGX telescope (direct USB AUX, northern firmware 7.17.25; site and latitude-derived Sync coordinates privacy-rounded with residuals preserved); Smart DewHeater Controller 2x (Switch, USB)
- **Gemini** - Astro Flat Panel Cover Lite, Astro Automatic FlatPanel v2, Motorized Flat Panel V3 (CoverCalibrator); Astro Focuser Pro (Focuser); Power & Data Hubs Advanced 3 (Switch)
- **GPhoto** - Nikon D5300, D3200, D3300 and Canon EOS 4000D, 70D, 250D, 600D cameras (libgphoto2, USB)
- **iOptron** - HEM27, HAE43, HAE29C, HAE16 telescopes; iCAM178M, iCAM462C, iCAM464C cameras; iEFW-15, iEFW-18 filter wheels; iEAF, iAFS2 focusers; iMate PowerBox switch
- **OnStep** - TeSeek HM-17 telescope; a DIY OnStepX controller (CNC Shield V3, ESP32): telescope over USB, focuser, rotator and switch (`DIY OnStepX CNC3 ESP32/`, `DIY OnStepX CNC3 ESP32 Focuser/`, `… Rotator/`, `… Switch/`)
- **Open-Meteo** - forecast API (ObservingConditions); site coordinates redacted
- **Pegasus Astro** - Falcon Rotator v2 (Rotator)
- **Player One** - Ceres 462M, Uranus-C PRO, Mars-C II cameras; PW8 filter wheel; Uranus-C PRO thermal switch
- **PrimaLuceLab** - ESATTO 2" LP, ESATTO 2", SESTO SENSO 3 and SESTO SENSO 3 SC focusers; ARCO 2 rotator (plugged into the ESATTO, sharing its USB link); ECCO2 environmental module (ObservingConditions, its own USB port); ALTO-1 and ALTO-2 cover motors (CoverCalibrator, no calibrator)
- **QHY** - QHY268C, miniCam8M cameras; miniCam8M CFW filter wheel
- **Rainbow Astro** - RST-135E telescope (USB; ConformU run from a macOS client against AlpacaBridge on arm64, with the pulse guide tolerance at 2 arc-seconds for the mount's 0.1 s RA readout)
- **Remote Alpaca** - no hardware report. A fake report for the ObservingConditions proxied device over a scripted upstream (`Remote Alpaca/Fake/`), and reports of proxied devices run against the ASCOM Alpaca Simulators (OmniSim) through this server (`Remote Alpaca/OmniSim/OmniSim-<deviceType>-Linux-arm64.txt`); a simulator is not hardware
- **Sky-Watcher** - two drivers share `Sky-Watcher/`. Direct motor controller (EQMOD): Wave 100i telescope (USB and Wi-Fi reports); EQM-35 Pro telescope (built-in USB; site coordinates rounded to whole degrees). SynScan V3/V4 hand controller (serial): HEQ5 PRO and EQM-35 Pro telescopes; site coordinates rounded to whole degrees
- **SVBONY** - SV905C2 camera; SV241 Pro power box switch; SC715C camera (rebadged ToupTek G3M715C, served by the ToupTek driver); SC571CC camera (rebadged ToupTek ATR2600C, served by the ToupTek driver)
- **ToupTek** - GPCMOS01200KPF, GPCMOS02000KPA, ATR2600M, GPM662M, ATR585M, G3M678C cameras (also G3M715C and ATR2600C, whose reports are filed under `SVBONY/SC715C/` and `SVBONY/SC571CC/` after the badges they were validated under); AFW-M filter wheel; AAF focuser; ATR2600M and ATR585M thermal switches; StellaVita PowerBox switch
- **WandererAstro** - WandererCover V4 (CoverCalibrator); SFW36S filter wheel; WandererRotator Mini V2 and Lite V2 (Rotator); WandererBox Pro V3 (Switch)
- **WeeWX** - HTTP JSON ObservingConditions source; fake report under `WeeWX/Fake/` (a scripted feed)
- **ZWO** - ASI120MM Mini, ASI174MM Mini, ASI178MC, ASI290MM Mini, ASI294MC Pro, ASI462MM, ASI533MC Pro, ASI585MC Pro, ASI662MC, ASI2600MC Pro, ASI2600MM Pro, ASI6200MM Pro cameras; EFW filter wheel; EAF, EAFN focusers; CAA rotator; Dew Heater, ASIAIR Pro, ASIAIR Plus (Pi CM4 and RK3568) switches; AM3, AM5N telescopes

## Notes

- **Scrub observing-site coordinates before committing a telescope report.** ConformU reads
  `SiteLatitude` / `SiteLongitude` / `SiteElevation` off the mount and prints them at
  house-level precision, several times each (including the "restored original" and derived
  "Test value" lines). Round latitude and longitude to the nearest degree, keeping the
  hemisphere and rough region so the log stays coherent, and elevation to the nearest 100 m.
  ConformU formats with the machine's locale, so check for a comma decimal separator
  (`+48:03:00,0`) as well as a period. This is a privacy matter for the contributor who ran
  the test, not a correctness one — the assertions the report exists to carry are unaffected.
- All drivers must pass ConformU verification before being added to the supported drivers list
- Test results are generated using ConformU version 4.1.0 or later
- For more information about ConformU, see the [ASCOM ConformU documentation](https://ascom-standards.org/)
