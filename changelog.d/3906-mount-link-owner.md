### Breaking changes
- **iOptron, Celestron NexStar and SynScan telescopes: a second mount of the same brand is refused while one is connected** (AlpacaCore, issue #3906): connecting a second entry used to take the connection away from the first. The second Connect now fails, and the message says that another mount is connected. If you have two entries for one mount, for example one for USB and one for the network, disconnect the first before you connect the second.

### Fixed
- **iOptron, Celestron NexStar and SynScan telescopes: a second configured mount entry no longer disturbs the one in use** (AlpacaCore, issue #3906): the entries of one brand shared one connection, so a Connect, Disconnect or removal of a second entry could close the link of the mount in use, and its AbortSlew and MoveAxis stops could reach that mount. Each entry now has its own connection. One mount of each of these brands can still be connected at a time; for a second Connect, see Breaking changes. When an entry lost its link during motion, the stop it owes waits for that entry's own next Connect and is never sent to the other mount. Not tested on hardware.

### Added (tests)
- **Shared mount scenarios for two configured entries** (issue #3906): a second entry's Connect and commands, an entry that lost its link, and a stop owed to a lost entry, over every mount with a sequence test. Cases for iOptron, Celestron and SynScan check that of two entries that connect together one gets the link.
