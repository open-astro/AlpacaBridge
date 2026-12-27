### Fixed

- **A PrimaLuceLab focuser Halt arms its wait for the stopped position before the stop goes out** (follow-up to #3599). A Move started in the moment between the stop's answer and that wait being armed could be treated as part of the Halt: one extra `ABS_POS` request and a 500 ms wait at its target. The focuser was never sent to a wrong position.
