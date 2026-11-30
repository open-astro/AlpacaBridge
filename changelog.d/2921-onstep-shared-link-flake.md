### Fixed (tests)

- **OnStep shared-link pulse-guide case no longer starves the telescope ticks** (issue #2921). The case "a focuser poll keeps a telescope pulse guide inside its settle and measure bounds" ran the focuser poll in a tight loop. The poll took the link back each time it let go, so under load the telescope's tick could wait for the link longer than the 5 s settle bound, and the case failed at its settle rendezvous. Now each telescope exchange that goes to the wire queues one focuser poll, which races it for the link. The asserts did not change.
