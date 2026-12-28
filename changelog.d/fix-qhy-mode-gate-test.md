### Fixed (CI)

- **The QHY test for a readout mode change no longer fails at random or takes 30 seconds** (#3911, merge queue run 51175571961): Connect sets mode 0 since #3911, and the test held that call instead of its own mode change. It now holds only the change it tests.
