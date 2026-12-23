### Breaking changes

- **WandererRotator: Reverse mirrors the angle, and Sync is refused during a move** (AlpacaCore, issue #3912): a change of Reverse now changes `Position` and `MechanicalPosition` at once (a mechanical 30 reads 330) and the driver applies it, where before it changed the motor's direction in the unit and the angle stayed. An upgraded rotator reads the same Reverse as before. `Sync` while the rotator moves is `InvalidOperation`.
- **WandererRotator: a saved Sync offset can be wrong after the update if it was set while the unit's angle was below zero** (AlpacaCore, issue #3912): the old driver measured it from the wrong angle. Sync once more to correct it.

### Changed (tests)

- **ConformU over the WandererRotator fake waits up to 120 s for a move** (scripts, issue #3912): one of its moves is now a 270 degree turn of about 65 s, and ConformU's default is 60 s. A ConformU run on the real rotator needs the same setting.

### Fixed

- **WandererRotator: an angle below zero keeps its sign** (AlpacaCore, issue #3912): a turn from 0 to 350 read 10 after the move (V1 firmware) or after the next Connect (V1 and V2), and the next move went to the wrong place.
- **WandererRotator: a Connect after more than 400 degrees of turning keeps the position** (AlpacaCore, issue #3912): it reset the unit's angle to zero but kept the Sync offset, so `Position` was wrong.
- **WandererRotator: moves no longer wind up the cables** (AlpacaCore, issue #3912): every move ends within 185 degrees of the unit's zero, either way. Every angle can still be reached, but a move can go the long way round and take up to about 86 s. A rotator that connects already wound further logs a warning, and the next moves turn it back.
- **WandererAstro SFW wheel: a move back to the slot the wheel just left no longer reads as arrived at once** (AlpacaCore, issue #3912): `Position` stays -1 until the wheel reports its slot after the command. With no report it fails after 30 s.
- **WandererRotator: a Sync that meets a Disconnect no longer saves an offset taken from angle 0** (AlpacaCore, issue #3912): it is `NotConnected`, and so are the other members that read the angle.
- **WandererAstro: a thread the system refuses no longer leaves a device stuck** (AlpacaCore, issue #3912): the Connect of a cover, wheel or box fails and frees its port, and a rotator move fails before the motor starts.
