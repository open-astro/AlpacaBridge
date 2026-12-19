### Changed (Tests)
- **The camera, ZWO, remotealpaca, accessory and HTTP server tests take the same branches on every run** (#3371): 43 new AlpacaCore cases and 2 new HTTP server cases hold a driver at the step where two threads race, and the shared registries are first used before `main()`. Before this, which branches ran depended on thread timing, so the branch coverage of the same source changed between CI runs. The ToupTek camera, ZWO mount, Jackery and WandererAstro filter wheel drivers get test hooks that are empty in production.
### Changed (Core)
- **A serial link records its loss and the reason for it under one lock** (#3371, `util/serial_link.h`): when two threads find the same loss, one of them records it. Clients see no change.
