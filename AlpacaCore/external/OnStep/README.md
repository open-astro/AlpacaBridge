# OnStep Mount Resources

This directory holds the OnStepX protocol reference the AlpacaCore OnStep telescope driver is
checked against.

## Files

- **COMMAND_REFERENCE.md** - the OnStepX command reference, copied unmodified from
  [hjd1964/OnStepX](https://github.com/hjd1964/OnStepX) `docs/reference/commands.md`
  (upstream moved it there from `docs/COMMAND_REFERENCE.md`, by way of `docs/reference/COMMAND_REFERENCE.md`)
  - Commit: `b5ec2dc828b6ade56fe89fcff54bb650e982815b` (last changed upstream 2026-12-13)
  - sha256: `e7cff07ec9641d918853d07c0c43cd30aca4325467278188b20e82ca3152a2be`
  - Covers OnStepX (firmware 10.x). The older OnStep firmware (4.x, branch `release-4.24`)
    documents its commands in the comments of `Command.ino` in
    [hjd1964/OnStep](https://github.com/hjd1964/OnStep); where the two differ for the commands
    the driver sends is listed in `.github/instructions/onstep.instructions.md`
    ("OnStep 4.x and OnStepX").
- **LICENSE** - the GNU General Public License, version 3, from the same OnStepX commit.

## Copyright and license

OnStepX is Copyright (C) 2021-2026 Howard Dutton and is free software under the GNU General
Public License, version 3 or (at your option) any later version. `COMMAND_REFERENCE.md` is part
of OnStepX and is distributed here unmodified under that license; its full text is in `LICENSE`.

## Updating

Replace `COMMAND_REFERENCE.md` with the file at a newer OnStepX commit, update the commit and
sha256 above and the pinned link in `.github/instructions/onstep.instructions.md`, and re-check the
"Commands this driver sends" table there against it. Do not edit the copy itself.
