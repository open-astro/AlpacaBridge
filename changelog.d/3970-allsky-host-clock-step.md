### Fixed

- **Allsky camera: a host clock step while connected reaches the night check at the next poll**, issue #3970. The driver read the wall clock only at Connect, so a board with no battery-backed clock that booted hours behind and was stepped by NTP after a client connected kept computing the sun for the old time: CloudCover read "only measured at night" in the dark until something reconnected the device, and a Conditions Safety monitor never does. Each poll now reads the wall clock again and logs a step of a minute or more; frame times and the 5-minute compare stay on the task clock.
