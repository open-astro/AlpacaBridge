---
applyTo: "AlpacaCore/src/vendors/conditions/**,AlpacaCore/include/alpacacore/vendor/conditions/**,AlpacaCore/tests/*conditions*"
---

### Conditions safety monitor

Device: SafetyMonitor (vendor `conditions`, name "AlpacaBridge Conditions Safety"). It measures nothing: it applies
safety rules to other ObservingConditions devices of the same bridge, chosen by device number, much as the ASCOM
ObservingConditions Hub picks a driver per property. A weather device (`weatherDevice`: OpenWeather, WeeWX, ...)
gives RainRate, WindSpeed, WindGust and Humidity; a cloud device (`cloudDevice`, -1 for none: a cloud sensor such as an allsky camera)
gives CloudCover too. Every CloudCover that has a value counts and the cloudiest decides (the status text names the
other): a camera that an overlay or hot pixels fool reads too few clouds, so neither source may overrule the other
toward "clear". The weather device's CloudCover decides alone while the cloud device reports daylight or when there is
no cloud device.

A cloud device without a value is unsafe (#3917), whatever the weather device reads: an allsky camera that froze or has
no two frames to compare yet (ValueNotSet), a device with no CloudCover sensor, a value that is no number. Only
`CloudCoverDaylight` (`observingconditions_driver.h`, a `ValueNotSet` with its own type) means "nothing to measure by
day" and has no rule. The type travels with the one read, so night falling between two reads cannot turn a missing
value into daylight, and no error text is parsed. It does not cross the Alpaca protocol: an allsky camera of another
bridge, proxied by `remotealpaca`, is unsafe by day. A weather device that has no CloudCover sensor (WeeWX) has no
cloud rule; one that has it and gives no value is unsafe unless the cloud device has just measured the sky.

- Sources are looked up through a seam (`ConditionsSource`; default `registered_observingconditions`, the
  `management::DeviceRegistry`) on every evaluation and never cached, so a device removed or re-added in the web UI
  is seen at the next read. Not through the remote-alpaca driver: its self-loop guard refuses this bridge's own
  address.
- Getters read the sources' getters, which answer from their own caches (decision 0016); no lock of this driver is
  held across a source read, and `mutex_` (the verdict) stays the leaf. So every ObservingConditions driver that can
  be a source must be a decision 0016 adopter (`docs/adoption/0016-getters-never-wait-on-device-io.md`): one whose
  getters waited on device I/O would make this IsSafe wait on it too.
- Unsafe at once when: rain > 0; wind, gusts, humidity or clouds above their limits; a source is not registered or
  not connected; the weather device's newest reading (TimeSinceLastUpdate("")) is older than `maxWeatherAgeMinutes`
  or never came; the cloud device's CloudCover is missing (above) or older than `maxCloudAgeMinutes`; or a sensor read
  fails with any code other than PropertyNotImplemented or ValueNotSet. RainRate, WindSpeed, WindGust and Humidity that
  the weather device does not report (those two codes) have no rule: OpenWeather reports WindGust only once it has seen
  one. At the limit is still safe. An allsky camera drops its value at its own stale bound (15 min or three polls), so
  a larger `maxCloudAgeMinutes` has no effect with one.
- Each age is read before its values: a frame that lands between the two reads must not lend its age to the older cover.
- Safe only after every rule has held for `holdOffMinutes` (also after a connect), measured on the task clock
  (decision 0005; steady, so a wall-clock step on an SBC with no RTC neither ends the hold-off early nor makes it
  negative). IsSafe throws NotConnected while disconnected; the `status` Action returns the verdict and its reasons.
- Connect connects every configured source that is not connected (a missing or failing source fails the connect
  with NotConnected and the source's own message). The poll is a `util::AsyncOperation` slot body (decision 0006)
  that waits `pollIntervalSeconds` on the same task clock and only re-reads the sources: it never connects one
  (decision 0009 rule 4), so a source that dropped is unsafe until a client connects it or connects this monitor
  again. Disconnect joins the poll without `mutex_` held (only `transition_mutex_`, which the poll never takes) and
  leaves the sources connected for their other clients. A start the slot refuses fails the Connect and changes
  nothing. Tests drive the hold-off and the poll through `FakeTaskClock` (`tick`, `connect_and_park`), never a sleep.
