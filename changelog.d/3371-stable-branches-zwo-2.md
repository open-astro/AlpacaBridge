### Changed (tests)

- **Two ZWO branches that only some CI runs took are now covered in every run** (AlpacaCore, vendor `zwo`): one new test case aborts an exposure before its first trigger, and one loses the link of an AM mount between the two targets of a GOTO. The case for a MoveAxis time limit during a Disconnect now also checks the stop of the Disconnect. No driver behaviour changes (#3371).
