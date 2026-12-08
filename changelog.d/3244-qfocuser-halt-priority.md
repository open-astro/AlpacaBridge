### Fixed

- **QHY Q-Focuser: `Halt` no longer waits behind the background position and temperature reads** (QHY, issue #3244, found by the #2137 rig check): after every temperature read the focuser goes quiet for about half a second and then sends a garbled duplicate reply. A `Halt` sent right after Connect waited behind two of those background reads and then for the quiet spell itself, about 1.24 s against ConformU's 1 s target. Commands (`Move`, `Halt`, the settings) now go ahead of the background reads, which step aside within about 10 ms and ask again afterwards. A command caught behind the garbled reply is nudged out about 50 ms after it instead of 200 ms.

### Added (tests)

- QHY Q-Focuser: the test fake now copies the firmware's quiet spell and garbled duplicate reply after each temperature read. A `Halt` sent while the background read is stuck in that spell finishes within 1 s, a reply held behind the garbled frame arrives well within the old 200 ms nudge (the test allows 180 ms), and a background read sends no extra nudge once a command is waiting.
