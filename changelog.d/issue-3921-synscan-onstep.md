### Breaking changes
- **OnStep: GuideRate is an error when the mount does not report its guide rate** (AlpacaCore, issue #3921): GuideRateRightAscension and GuideRateDeclination used to answer half the sidereal rate for a controller that did not answer the guide-rate read. They now fail with "GuideRate is unknown". Pulse guiding still works. If your guiding program asks for the guide rate, enter the pulse-guide rate set in your controller by hand. If the controller normally reports its rate, disconnect and connect again to read it once more.

### Fixed
- **OnStep: no made-up GuideRate** (AlpacaCore, issue #3921): a guide rate the mount did not report was given as 0.5x sidereal, which could mislead a guiding calibration. For what a client sees now, see Breaking changes.
- **SynScan: a landing move that could not be stopped no longer runs on** (AlpacaCore, issue #3921): a slew ends with short timed moves at the guide rate. When the stop of such a move failed three times, or its start failed, the slew reported the error but the axis could keep creeping with nothing left to stop it. The axis now reads as moving and is stopped by the MoveAxis time limit, a Disconnect or the next Connect, also when a newer slew or an AbortSlew had taken over. Slewing keeps the landing error.
- **SynScan: Tracking reads true again after a delayed RA stop** (AlpacaCore, issue #3921): when an RA stop failed and the driver stopped the axis later and turned tracking back on, Tracking stayed false and slews were refused while the mount tracked.
- **OnStep: a reconnect is no longer undone by the lost session** (AlpacaCore, issue #3921): when the mount stopped answering just as a client connected again, the old status poll could declare the new link lost or crash the driver. The old session's threads now end before the reconnect.
- **OnStep: a blocking slew ends with its connection** (AlpacaCore, issue #3921): after a Disconnect and a new Connect, a SlewToCoordinates, SlewToTarget or SlewToAltAz still waiting from before reported success. It now fails with NotConnected. Alpaca requests do not use these calls.
- **SynScan MoveAxis stays limited after an AbortSlew that did not take** (issue #3921): the handset does not confirm these stops, so the time limit of the MoveAxis now ends only once the driver has checked that the mount stands still.

### Added (tests)
- **Shared mount scenario for a blocking slew across a Disconnect and Connect** (issue #3921): every mount with a sequence test runs it.
