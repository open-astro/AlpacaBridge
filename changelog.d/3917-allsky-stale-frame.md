### Added (tests)

- **The allsky camera settings have a config round-trip test** (AlpacaHTTP, issue #3917): every field is saved and read back through the HTTP API.

### Fixed

- **The conditions safety monitor is unsafe when its cloud device gives no cloud reading** (AlpacaCore, issue #3917): an allsky camera that froze at night, that has no two frames to compare yet, or a cloud device with no CloudCover sensor makes `IsSafe` false until a reading comes, with the reason in the `status` action. Before, a missing cloud cover had no rule, so a frozen camera turned the monitor safe again after 15 minutes. Daylight alone is still no reason to be unsafe. A weather device that has CloudCover but gives no value is unsafe too when no cloud device has a reading.
- **An allsky camera's Connect ends within about a second of a Disconnect** (AlpacaCore, issue #3917): also when the camera's server takes the connection and never answers, and when the conditions safety monitor started the Connect. Before, it waited out the request timeout (60 s by default).
- **An allsky camera's Refresh returns at once** (AlpacaCore, issue #3917): it wakes the image poll instead of downloading a frame on the client's call. The old reading keeps its age until the new frame is there. A failed Refresh is logged and no longer an error of the call. An older frame can no longer replace a newer one.
