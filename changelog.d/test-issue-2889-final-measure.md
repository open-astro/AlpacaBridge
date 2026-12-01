### Fixed

- Sky-Watcher attempts the stop on each axis independently during Disconnect, AbortSlew, Unpark, cancelled or failed slew startup, and Park or FindHome timeout. A stop the mount refused remains owed to the next connection. (#2889, #3052)
- A Sky-Watcher Park, FindHome or GOTO dispatched on an old connection can no longer start movement or clear tracking after reconnect. (#3071)

### Added (tests)

- Cover expired Sky-Watcher position telemetry, an interrupted duty cycle, guide pulses during a hemisphere change, and the reported Dec rate after a newer jog takes over. (#2889)
