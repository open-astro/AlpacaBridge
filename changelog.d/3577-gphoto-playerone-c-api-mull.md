### Fixed (CI)

- **Weekly mutation testing checks the GPhoto and Player One SDK wrappers**, AlpacaCore, issue #3577. The job now runs each wrapper against the C API test suite that calls it. Before, it ran only the main suite, so almost every edit to a wrapper looked untested and a real gap could not be seen.
