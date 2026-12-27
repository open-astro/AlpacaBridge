### Fixed

- **An overlong ZWO mount clock reply no longer stops the server** (AlpacaCore, vendor `zwo`, issue #3539): the `:GMTI` reply is refused above 64 characters. A reply with a run of about 40000 spaces overflowed the stack inside `std::regex`.
- **A ZWO mount guide rate of `nan` or `inf` is refused** (AlpacaCore, vendor `zwo`, issue #3540): the driver stored it as a good reading.

### Added (tests)

- **Fuzz targets for the network parsers** (AlpacaCore, AlpacaHTTP, issue #3431): six new libFuzzer targets read Alpaca discovery datagrams, Celestron beacons, replies of an upstream Alpaca server, and Sky-Watcher, iOptron and ZWO mount replies. CI replays each checked-in corpus, and the nightly run fuzzes each target for five minutes. The mount wrappers' reply parsing is split from the send functions for this, with no change in behaviour.
