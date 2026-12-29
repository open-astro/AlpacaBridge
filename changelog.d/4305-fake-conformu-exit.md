### Fixed (CI)

- **The test server of the `ConformU fake` job no longer crashes when it stops** (#4305). In the ToupTek and Altair rows, the server destroyed the simulated SDK before the driver that still used it. It now destroys the driver first, and a server that crashes fails its row; before, the job ignored the crash. Test code only: the installed server does not change.
