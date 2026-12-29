---
applyTo: "AlpacaCore/src/vendors/allsky/**,AlpacaCore/include/alpacacore/vendor/allsky/**,AlpacaCore/tests/*allsky*,AlpacaCore/fuzz/fuzz_allsky_image.cpp,AlpacaCore/external/stb/**"
---

### Allsky

Device: ObservingConditions, CloudCover only, from the star count in the image an allsky camera publishes (issue
#3761). Nothing runs on the camera computer: the driver reads any JPEG the camera serves over http or https (the
Allsky software's `image.jpg`) through `util::HttpClient` (decision 0023). The `conditions` safety monitor can read
this device as its cloud device: see `conditions.instructions.md`.

#### Decoding

The frame is decoded to grayscale by the vendored `external/stb/stb_image.h` (pin and update steps in
`external/stb/README.md`; CMake checks its sha256). It is compiled only into `allsky_image_analysis.cpp`, static and
JPEG-only, with no stdio, HDR or linear paths. Not libjpeg: the server process already holds libjpeg builds of two ABI
versions, and a mixed call aborts the decode.

- A frame over `kAllskyMaxImageBytes` (16 MiB) is refused by the HTTP client; one over `kAllskyMaxPixels` (25 MP) is
  refused from its header (`stbi_info_from_memory`) before any pixel is decoded.
- The decoder walks the whole picture once per scan, so a frame with more than `kAllskyMaxScans` (64) scans, or more
  than `kAllskyMaxScannedPixels` (16 scans of 25 MP) over all of them, is refused before it is decoded: a 1 KB file
  with 100 empty scans held a core for 13 s, and Disconnect waits for the decode.
- A frame without its JPEG EOI marker (fetched while the camera writes it) is refused, never decoded: the decoder
  would fill the rest grey, a starless "cloudy" sky. The held reading stays.
- `fuzz_allsky_image` runs the decode and the star count on arbitrary bytes (corpus in `fuzz/corpus/allsky_image/`). Its
  nightly job allows 60 s for one input, not 10 s: the largest frames the caps admit take 10 to 25 s in the sanitizer
  build (#4235). Raise a cap and that limit together.

#### Star count

- `analyse_allsky_image` halves the frame (2x2 mean), smooths it (sigma 1 px) against single-pixel noise, takes the
  star-free background from a grey opening (7 px) and a 15 px box, and counts 7x7 local maxima 8 robust sigma above
  it inside the sky circle (`roiCenterX`/`roiCenterY` of the width/height, `roiRadius` of the height), away from
  saturated areas grown by 12 px (the moon and its glare).
- Only stars that moved count (`allsky_moving_stars`, `kAllskyStaticCompareAge` = 5 min): each frame is compared with
  the newest held frame at least 5 minutes older and of the same size (positions kept 2 h); a detection within 1 px
  of one there stands still and is no star: overlay text, a logo, a frame edge or a hot pixel. Counting them errs
  toward "clear", the unsafe side, so CloudCover is `ValueNotSet` until such a frame exists. Five minutes move a star
  1.25 degrees at the celestial equator; stars near the pole move less and drop out, which errs toward cloudy.
- A frame with more than `kAllskyMaxStars` (20,000) point sources is a pattern or noise, not a sky: its positions are
  dropped, CloudCover is `ValueNotSet`, and it is held as no reference (compared with no positions, every later
  detection would count as moved, toward "clear").
- The positions of at most `kMaxHeldFrames` (32) frames are held, `kHeldFrameSpacing` (20 s) apart or more. A frame that
  a `Refresh` brings sooner is measured but not held, so a client that refreshes often never pushes out the frame 5
  minutes older.
- CloudCover = 100 % minus the share of `clearSkyStars` (default 200) in the moved stars, clamped to 0-100 and rounded to whole percent.

#### When CloudCover has a value

`ValueNotSet` (never a guess) while the sun is at or above -6 degrees, when no frame was analysed yet, when no frame 5 minutes older exists, when the reading is
older than `max(kAllskyStaleAfter (15 min), 3 x poll_interval)` (a camera that stopped publishing). The sun
(`sun_altitude_deg`, NOAA low-precision) is checked when CloudCover is read, on wall time read at Connect and again at
each poll and advanced by the task clock in between (decision 0005), not on the frame's time: a 304 keeps the frame,
and its own time would leave a night frame "night" past sunrise. The read at each poll carries a host clock step while
connected to the next poll (#3970): a board with no battery-backed clock can boot hours behind, connect, and be
stepped by NTP later, and a Conditions Safety monitor never reconnects it.

The sun is checked before the other reasons, and daylight is thrown as `CloudCoverDaylight`
(`observingconditions_driver.h`), a `ValueNotSet` with its own type: the `conditions` monitor has no cloud rule by day
and is unsafe on every other missing value, so a stale frame by day (daytime capture off) must read as daylight, and
nothing else may throw that type. The wall clock and the configured site decide it: a wrong system time or a default
latitude and longitude can read night as daylight.

An identical frame (same body hash) keeps the reading's time, so a camera that republishes one frame still ages out.

A client's Disconnect and Connect drop the held reading and the HTTP validators (`clear_reading_locked`), but keep the
star positions (#3865): a client that reconnects more often than every 5 minutes (OpenAstroAra does) would otherwise
never get a value. Each frame keeps its task-clock time, which a Connect does not restart, so the compare still needs a
frame 5 real minutes older. Frames older than `kStarHistory` (2 h) are dropped before the compare: they can stand
from before a long Disconnect, and after a sidereal day the stars stand where they stood. A lost camera (the link-loss
path in `note_poll_failure`) clears the positions too, so the next Connect starts over.

#### Fetch and link

- Connect sends one HEAD (a 405 or 501 counts as reachable; any other status of 400 or more fails the Connect) and
  starts the poll (decision 0006), which fetches at once and then every `pollIntervalSeconds` (default 60 s, the
  Allsky software's usual cadence). `timeoutSeconds` (default 60) bounds one whole download: a slow link wants a few
  minutes here and a poll interval of 300 s or more.
- Each poll is a conditional GET: the held reading's `ETag` and `Last-Modified` go back as `If-None-Match` and
  `If-Modified-Since`; a 304 downloads and decodes nothing and is a good fetch. A 304 to a request without validators
  is an error. The validators are dropped with the reading on Disconnect.
- A 404 to that HEAD is asked once more after `kAllskyProbeRetryDelay` (2 s, on the task clock): a camera's server can
  answer one 404 between two good frames, as a poll tolerates it (#3819). A second 404 fails the Connect with the same
  message, so a wrong URL still fails it. The wait checks the abort (next point) every 50 ms.
- One `util::HttpAbort` ends the HEAD, the retry wait and the poll's download, within about a second. It holds while a
  Disconnect waits or runs (`disconnects_`, counted before `transition_mutex_`, which a Connect holds for its whole
  HEAD), while one is recorded against an async Connect (`connect_cancel()`), and for good from the destructor. Nothing
  resets it, so a Connect that starts late never erases the destructor's abort. A Connect ended so fails `NotConnected`
  ("Allsky camera connection cancelled by Disconnect"); an aborted poll is no failed poll.
- `Refresh` wakes the poll (`util::AsyncOperation::wake()`) and returns. The poll fetches after the call, also when it
  was downloading during it, so only the poll thread stores a reading and an older frame never replaces a newer one.
  Until the new frame is there, CloudCover and `TimeSinceLastUpdate` answer from the held one. A failed Refresh shows as
  an age that goes on growing and one INFO line.
- Link loss is the WeeWX policy of [decision 0009](../../docs/adoption/0009-link-loss-and-relink-policy.md): three
  failed polls latch a fault (`DriverException` on CloudCover and `TimeSinceLastUpdate`, `Connected` stays true), a
  fault standing past `max(util::kLinkStalenessBound, 2 x poll_interval)` loses the link, and only the client's
  Connect relinks. A failed `Refresh` does not count, and no `Refresh` moves the next scheduled poll.
- Getters answer from the last analysed frame under the leaf `data_mutex_`; the download and the decode run outside
  it (decision 0016).

#### Calibration

`clearSkyStars` depends on the camera, lens, exposure and moon. Set it from a clear, moonless night: the poll logs
each frame's count at debug level ("Image: N stars, M moved, ..."); take about the typical moved count. Fit the sky circle so the
horizon, trees, overlay text and the dome edge stay outside it. Tuned on Isartalsternwarte frames (Allsky v2024.12.06,
2028x1520, 60 s): a clear night 120-260 moved stars, haze 1-20, overcast or a wet dome 0-1.

#### Tests

`test_allsky_observingconditions.cpp` runs the analysis on generated star fields (stb_image_write, tests only) and the
driver on `FakeTaskClock` over a `FakeHttpClient` responder that plays the camera's web server (HEAD, ETag, 304); the
abort cases run the real curl client against `LoopbackHttpServer`. `test_allsky_concurrency_stress.cpp` runs behind
`LockedHttpClient`. Fake evidence only: no ConformU row yet.
