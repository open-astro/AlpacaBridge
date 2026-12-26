### Fixed

- **Bisque, iOptron, OnStep, Rainbow Astro and Sky-Watcher mounts: an older stop check never replaces the check of a newer AbortSlew**, issue #4057. A time limit, the status poll, an Unpark or a failed slew could start its own check just after a client's AbortSlew started one, and the newer check was lost. `Slewing` could then stay true, `PulseGuide` and `SetPark` could stay refused, or a stop that the mount ignored was not sent again. On iOptron an older check that waited for the wire could also cancel the newer one.
