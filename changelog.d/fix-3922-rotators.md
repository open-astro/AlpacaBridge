### Breaking changes
- **iOptron iFR rotator: a Sync that cannot restore Reverse fails** (AlpacaCore, issue #3922): it used to report success and leave the rotator turning in the normal direction. **After upgrading:** when Sync fails with "did not go back to Reverse", set Reverse again and repeat the Sync.
- **PrimaLuceLab focusers and ARCO, iOptron iFR focuser, ZWO CAA: a move that a Halt or a Disconnect overtakes fails** (AlpacaCore, issue #3922): it used to report success and start after the Halt. **After upgrading:** a client whose move fails with InvalidOperation must send the move again if it still wants it.

### Fixed
- **PrimaLuceLab focusers and ARCO, iOptron iFR focuser, ZWO CAA: a Halt stops a move that is still waiting to be sent** (AlpacaCore, issue #3922): the stop could reach the device before the move, and the motion still started. For the error the move gets, see Breaking changes.
- **iOptron iFR and PrimaLuceLab: a Connect during the last Disconnect of a shared unit works** (AlpacaCore, issue #3922): it was refused with "already in use" while the port was still closing; it now waits for the close.
- **iOptron iFR: a Connect no longer waits for another unit's Connect** (AlpacaCore, issue #3922): each port opens on its own.
- **iOptron iFR rotator: Position and Reverse stay steady during a Sync with Reverse on** (AlpacaCore, issue #3922): a read in the middle of the Sync showed Reverse off and the mirrored angle. For a Sync that cannot restore Reverse, see Breaking changes.
- **ZWO CAA: MechanicalPosition is right while Reverse changes** (AlpacaCore, issue #3922): an angle read before the change could be reported in the new direction.
- **ZWO CAA and PrimaLuceLab ARCO: a Sync, a Reverse change and a move run one at a time** (AlpacaCore, issue #3922): one that fell inside another gave a wrong offset or a wrong target angle.
- **PrimaLuceLab focusers and ARCO: a refused move no longer hides a miss of the move before it** (AlpacaCore, issue #3922): IsMoving keeps watching the earlier move.

### Fixed (tests)
- **iOptron iFR unplug case** (issue #3922): the connecting thread no longer reads the fake's port path while the test unplugs it.

### Added (tests)
- **Halt, Sync and close races** (issue #3922): cancelled moves, one initiator at a time, a Connect during a close, refused superseding moves, and the shared link registry.
