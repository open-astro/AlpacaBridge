# OnStep Mount Resources

This directory holds the OnStepX protocol reference the AlpacaCore OnStep telescope driver is
checked against.

## Files

- **COMMAND_REFERENCE.md** - the OnStepX command reference, copied unmodified from
  [hjd1964/OnStepX](https://github.com/hjd1964/OnStepX) `docs/reference/commands.md`
  (upstream moved it there from `docs/COMMAND_REFERENCE.md`, by way of `docs/reference/COMMAND_REFERENCE.md`)
  - Commit: `8ec2ed3e39bb9b322924a6ecbb17158ec2fab79b` (last changed upstream 2026-12-12)
  - sha256: `bf9638dba546bbfa283f67e37b7784e26c38af0a7cb8bb71ccc1c1ba99250fd5`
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
