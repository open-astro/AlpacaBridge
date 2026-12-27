### Fixed (CI)

- **The CodeQL analysis is no longer cancelled just before it ends**: a run takes 14 to 30 minutes, and the job limit was 30 minutes. The limit is now 45 minutes.
