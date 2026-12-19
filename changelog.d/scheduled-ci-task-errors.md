### Fixed

- **The OnStep telescope no longer reports a running MoveAxis as ended after a late reply** (issue #3811). When the mount answered a position read after its timeout, the driver could read that answer as the next `:GU#` status. It has no guide-move letter, so `Slewing` went false while the axis still moved. The driver now refuses a status reply that has the shape of a coordinate or a rate, and the next poll reads the status again. The nightly mount sequence run found it.
