### Changed

- **OnStep: raw Command* reads are an exact list for both firmwares** (AlpacaCore, issue #2859): the OnStep raw-command policy used to pass any `:G...#` get except `:GX09#` and `:GX0E#`. It now passes only 205 whole gets taken from the OnStepX command reference and OnStep 4.24 `Command.ino` (cited at a pinned commit, not vendored), plus the 13 other reads. `:GXFA#`, which resets a counter on OnStep 4.x, and any `:G` command in neither firmware are refused with InvalidOperation unless "Allow raw motion commands" is on for the device.
