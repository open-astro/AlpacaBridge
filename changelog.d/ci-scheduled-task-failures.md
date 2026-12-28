### Changed (tooling)

- **The weekly mutation run leaves runners for pull requests** (CI, issue #3716 follow-up): `mutation-weekly.yml` now runs at most 20 of its 149 rows at once. Without a limit, a full run held up to 76 arm64 runners and a pull request left the merge queue on a timeout. A full run now takes about a day.

### Fixed (tests)

- **The new QHY and iOptron mutation survivors are settled** (tests, issues #3723 and #3149 follow-up): the last weekly run reported 21 new QHY survivors and 23 new iOptron survivors. New and stronger cases kill 18 of them, and the mutation baselines record the others with a reason. The cases cover a wheel or a focuser that is unplugged during a move, a handshake or a reconnect, an iEFW move that is first read after 30 s, a jog after an earlier jog, a PulseGuide after an aborted MoveAxis, and a QHY camera without a temperature sensor.
