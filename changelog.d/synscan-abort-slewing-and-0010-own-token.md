### Changed (docs)

- **SynScan: the instructions say when writes are accepted after AbortSlew.** Site, time and Sync writes are refused while AbortSlew checks its stop, and `Slewing` reads true in that time: 2.4 s on the EQM-35 Pro with the handset. The instruction file, one test comment and the #2586 entry of these notes said that the writes were accepted right after AbortSlew. Decision 0010 rule 7 and the `PolledState` header now also describe the status poll that publishes its frame under its own token after it waited out a stop (#4213). No behavior changes. (#3452)
