### Fixed
- **OnStep: a reconnect is no longer undone by the lost session** (AlpacaCore, issue #3921): when the mount stopped answering just as a client connected again, the old status poll could declare the new link lost or crash the driver. The old session's threads now end before the reconnect.
