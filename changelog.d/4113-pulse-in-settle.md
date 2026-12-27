### Changed

- **Bisque, iOptron, OnStep and ZWO AM telescopes: a `PulseGuide` during the settle time of a slew is refused** (AlpacaCore, #4113). These mounts moved for a `PulseGuide` during `SlewSettleTime`, while `Slewing` was still true. They now answer `InvalidOperation` and send nothing, as the other mounts do. The settle time runs to its end. A guiding client must wait until `Slewing` is false. On Bisque and ZWO AM, a `PulseGuide` with a duration of zero is now also refused during a slew, a Park and a FindHome, and on Bisque on an axis that a `MoveAxis` moves. Not tested on hardware.
