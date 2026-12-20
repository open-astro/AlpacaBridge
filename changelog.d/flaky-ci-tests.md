### Fixed (tests)
- **Serial fakes: a pulled fake's port number is not given to another test** (AlpacaCore, issue #3802): when a test unplugged a fake, Linux could give its `/dev/pts/N` to a fake in another test process. A driver that reconnected to the old path then opened and locked that other port, and the other test failed with "Device or resource busy". The fake now keeps its number reserved until it is destroyed, so the reconnect finds no port.
- **Remote Alpaca fake dome: a slew lasts 5 s, not 2 s** (AlpacaCore, #3824): ConformU expects Slewing to be true 3 s after it starts the slew that it aborts. The fake dome could stop before that, so the ConformU dome run failed at random.
### Fixed (CI)
- **All-vendors test shards: the time limit is 40 minutes, not 30** (issue #3802): with no compiler cache to restore, a shard passed all its tests and was then cancelled at 30 minutes while it collected coverage, so correct pull requests and merge-queue runs went red.
