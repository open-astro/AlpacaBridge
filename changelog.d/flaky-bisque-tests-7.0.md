### Fixed (tests)

- **Three Bisque tests from #4049 no longer fail at random**, tests only. Two of them moved the simulated clock while a reconnect was still in progress. The paused status poll then looked more than 30 s old, and the driver correctly reported a lost link. They now wait for the reconnect to end first. In the third, the simulated mount ended a FindHome at the Abort, so the driver could raise the stopped home before the test read Slewing. The simulated mount now homes on until the test ends the home.
