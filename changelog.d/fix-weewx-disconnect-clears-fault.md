### Fixed
- **WeeWX: a Disconnect during a reconnect clears the kept link fault** (AlpacaCore, issue #3416): after a lost feed, a Disconnect sent while a Connect was still starting stopped that Connect but left the old fault text in the management listing. Decision 0009 says the text lasts only until the next Connect or Disconnect, and now it does.

### Added (tests)
- **WeeWX recorded-Disconnect fault case** (issue #3416): one test case, and the last `skipped-gap` entry in the WeeWX mutation baseline is now classified `equivalent`.
