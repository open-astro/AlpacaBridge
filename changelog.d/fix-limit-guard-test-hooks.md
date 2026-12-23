### Fixed (CI)

- **Two Sky-Watcher motion limit tests no longer crash at random** (#3371, merge queue run 51188016892): the tests removed their thread hooks while the motion limit guard could still be using them. The hooks now stay until the test has disconnected the mount.
