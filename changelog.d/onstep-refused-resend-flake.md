### Fixed (tests)

- **OnStep: the refused re-send case waits for the re-send body before it steps** (tests, issue #2951): the re-send body reads the fake clock for its wait and then registers it, and the case stepped the clock 7 s once any task was waiting, which the MoveAxis cap body can be. A step that landed between the body's read and its registration was lost to it, so on a loaded sanitizer runner the newer move's re-send never went out. The case now takes the re-send body's thread from its spawn hook and waits for that thread on the clock before it steps.
