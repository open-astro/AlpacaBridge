### Fixed

- **A Park, GOTO or FindHome now stops a running MoveAxis first** (AlpacaCore, Bisque and iOptron, issue #3700). The axis kept its MoveAxis flag and its 60 s limit under the new motion, so a Park or GOTO that ran longer reported a MoveAxis failure, and PulseGuide stayed refused after it. If the stop cannot be sent, the new command is refused and the MoveAxis keeps its limit.
- **TheSkyX: the stop of a MoveAxis is verified** (AlpacaCore, issue #3701). After MoveAxis with rate 0, AbortSlew or a reconnect, the driver checks that the mount stands still and sends the stop again if it does not. If the mount still moves after three stops, Slewing raises an error. PulseGuide is refused until the check ends, as it already was after an AbortSlew of a slew.
- **TheSkyX: AtPark and AtHome no longer raise the failure of another motion** (AlpacaCore, issue #3702). AtPark raises a failed Park only, and AtHome a failed Park or FindHome only. Slewing still raises every failure.
- **Tests for the Bisque mutation survivors of the weekly run** (AlpacaCore, issue #3727). Thirteen of the 15 survivors now fail a test; two change nothing and are recorded as equivalent.
