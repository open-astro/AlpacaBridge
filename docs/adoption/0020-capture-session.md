# Camera capture session: adoption

The roster of [decision 0020](../decisions/0020-capture-session.md). It is kept out of the record so a PR that
adds or changes a row needs no `ADR authorized` comment; `scripts/check_docs_drift.py` check 23
compares it with the code.

## Adoption

The roster of camera drivers whose exposure runs in a session. `scripts/check_docs_drift.py` check 23 holds it to the code.

Scan: `AlpacaCore/src/vendors/*/*camera_driver.cpp`
Symbol: `CaptureSession`

| Driver | Source | State | Issue | Notes |
| --- | --- | --- | --- | --- |
| Player One camera | `AlpacaCore/src/vendors/playerone/playerone_camera_driver.cpp` | adopted | #1605 | pilot; no `detach()` left |
| ZWO camera | `AlpacaCore/src/vendors/zwo/zwo_camera_driver.cpp` | adopted | #1981, #2721, #2831 | the exposure runs in a session; rule 5: AbortExposure and StopExposure call `cancel()` and the body sends `ASIStopExposure` (up to 3.18 s on the rig, SDK 1.41); StartExposure and the geometry setters wait up to 5 s for it (#2831); `ASIGetDataAfterExp` takes no timeout but copies a frame the SDK already holds (rig, SDK 1.41: 8 to 10 ms for an 18 MB ASI533MC Pro frame on USB 3, 2 ms for an ASI120MM Mini frame on USB 2, #2721), so it is the one `get_image_data` call the rule allows |
| ToupTek camera | `AlpacaCore/src/vendors/touptek/touptek_camera_driver.cpp` | adopted | #2130, #3235 | the exposure runs in a session; rule 4: the body waits in `CaptureControl::wait_for_signal` until the SDK frame event, then makes one `Toupcam_PullImageV4` call; ConformU 4.6.0 on a real ATR2600M at 6.0.0~beta8 reports no errors, warnings or issues (`AlpacaCore/conformu/ToupTek/ATR2600M/Linux-arm64.txt`, #3235); Altair rides this driver |
| SVBONY camera | `AlpacaCore/src/vendors/svbony/svbony_camera_driver.cpp` | adopted | #1980 | rule 4: each bounded 500 ms `SVBGetVideoData` read is the poll step, and every pass goes through `CaptureControl::wait_for`, so the watchdog deadline ends the loop without a getter (ToupTek waits for its frame event instead) |
| gphoto camera | `AlpacaCore/src/vendors/gphoto/gphoto_camera_driver.cpp` | partial | #3331 | the exposure runs in a session and adds the actual exposure length (rule 7); rule 4: the native capture parks in `gp_camera_capture` (no cancel) and the bulb pumps wait inside bounded SDK calls, not `CaptureControl::wait_for` (rule 4), and AbortExposure joins a native capture for up to 30 s (rule 5); the session move and rule 7 landed with #1982 (`gphoto_camera_driver.cpp:1141`) |
| QHY camera | `AlpacaCore/src/vendors/qhy/qhy_camera_driver.cpp` | partial | #3332 | the exposure runs in a session; no `detach()` left; rule 5: the body polls `GetQHYCCDExposureRemaining` through `CaptureControl::wait_for` and calls `GetQHYCCDSingleFrame` only once the exposure is over, so an abort or a disconnect during the exposure waits one poll step; `GetQHYCCDSingleFrame` has no timeout, so in the readout, when `cancel_exposure` does not interrupt it, they wait for that readout (unmeasured; the driver's own comment puts a slow-mode readout at about 64 s, `qhy_camera_driver.cpp:1553`); the ConformU run on a real miniCam8M is reported (0 errors, #2135) |
| iOptron iGuider camera | `AlpacaCore/src/vendors/ioptron/ioptron_iguider_camera_driver.cpp` | adopted | #2720 | streaming UVC camera: the stream worker runs connect to disconnect in its own `AsyncOperation` slot ([decision 0006](../decisions/0006-async-operation-ownership.md)) and is not a session; an exposure is a session body that waits in `CaptureControl::wait_for_signal` (rule 4) until the worker hands it the first settled frame, the ToupTek pattern; AbortExposure stops no stream (the stream never stops, rule 5 has no SDK exposure to stop) |
