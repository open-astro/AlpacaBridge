### Added (tests)

- **Bisque Park poll: a lost link ends the body deterministically** (tests, refs #3170, #3163): the Park body's outer catch, the exit for a connected check that throws after the one-second wait, was reached only by a case that races the body's start, so the per-file line coverage gate read three lines missing on some runs. A new case parks the body on its wait first, loses the link while it sleeps, and checks that the next wake ends the body.
