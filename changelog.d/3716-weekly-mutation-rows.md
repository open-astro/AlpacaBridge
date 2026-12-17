### Fixed (CI)

- **The weekly mutation checks for iOptron, Bisque, QHY and Celestron can finish** (issue #3716). Every iOptron row now installs libgpiod 2, which the contract tests need. Two Bisque rows and two QHY rows that were at or near the six-hour limit are split in two. Three Celestron rows that lost their runner are split in two and run fewer tests at the same time.
- **A mutation that logs without end no longer stops the weekly job's runner** (issue #3716). Mull kept the output of each mutation in memory. Now it does not.
