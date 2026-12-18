# ToupTek AFW home/reconnect repro

A standalone program that uses only the toupcam SDK (no AlpacaBridge code). It reproduces a hang on the
AFW-M filter wheel: the wheel sometimes ignores a home command (`TOUPCAM_OPTION_FILTERWHEEL_POSITION = -1`),
Position reads slot 0 within 100 to 300 ms without ever reading -1, and the next move never lands
(Position stays -1). The state survives `Toupcam_Close` and `Toupcam_Open`; a move that lands clears it.

Temporary branch, shared with ToupTek; not for merge. Tracking issue: #3420.

## Build and run

```
gcc -O2 -I<sdk>/inc -o afwrepro afwrepro.c -L<sdk>/linux/arm64/glibc -ltoupcam
./afwrepro <cycles> <gap_ms> <writeback 0|1> <settle 0|1> [single 0|1]
./afwrepro 16 0 1 0      # reproduces the hang
```

Each cycle opens the wheel (EnumV2 + Toupcam_Open, read FILTERWHEEL_SLOT, optionally write it back), homes it,
closes it, waits `gap_ms`, opens and homes it again, then moves to slot 4, 5, 3 or 6 and waits up to 15 s.

- `writeback 1`: write FILTERWHEEL_SLOT back after reading it (as INDI toupwheel does).
- `settle 0`: count the home done after 3 consecutive non-negative reads, 100 ms apart.
- `settle 1`: the same, but only after a -1 read has been seen (6 s cap).
- `single 1`: one open, home and move per cycle, then `gap_ms`.

Each line prints the Position trace read every 100 ms after each home command.

## Results (2026-12-18, AFW-M 7-slot, RK3568, Debian 13 arm64, SDK 60.31488.20260519)

| Sequence | Moves landed |
| --- | --- |
| `16 0 1 0`: reopen at once | 4 of 16 |
| `16 0 0 0`: same, no slot write-back | 4 of 16 |
| `16 0 1 1`: home done only after seeing -1 | 8 of 16 |
| `16 1000 1 0`: 1 s between close and reopen | 8 of 16 |
| `16 1000 1 0 1`: one open per cycle | 11 of 16 (all failures before the first landed move) |

SDK 60.32549.20260908 and 62.33366.20261205 (beta) show the same hang. Full output: `results-2026-12-18.txt`.
