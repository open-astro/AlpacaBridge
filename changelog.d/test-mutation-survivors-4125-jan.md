### Added (tests)

- **Stop, disconnect and motion gaps that the weekly mutation run would report are closed** (#4125): a local mutation run over the lines that changed since the last weekly run found new survivors in 15 drivers. 36 new or renamed cases, and stronger checks in some old ones, now fail with those edits in the paths that stop a mount, end a jog, close a connection or abort an exposure. The other survivors have a written reason in the baseline of their driver. Eleven rows of the weekly run that came close to their time limit are split in two.
