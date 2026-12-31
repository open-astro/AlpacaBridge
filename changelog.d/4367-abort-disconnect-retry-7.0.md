### Fixed

- **ZWO cameras: a Disconnect right after AbortExposure no longer starts the aborted exposure again** (AlpacaCore, issue #4367): when the camera reported a failed frame, the client called AbortExposure before the driver's retry, and a Disconnect followed at once, the driver could start one more exposure while it closed the camera. The retry now stays stopped. Tested with a simulated camera only.
