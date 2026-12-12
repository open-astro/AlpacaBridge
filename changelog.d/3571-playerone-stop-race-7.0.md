### Fixed

- **Player One Camera Driver** (AlpacaCore): a Disconnect that raced a StartExposure no longer makes `ImageReady` or `ImageArray` raise `POAGetImageData failed: POA_ERROR_OPERATION_FAILED after POAStopExposure`. The disconnect marked the exposure as stopping before it took the driver lock, so an exposure that started between the mark and the SDK stop lost the mark and its broken download was kept as a failure. The mark now sits under the driver lock, in the same hold as the SDK stop, issue #3571.
