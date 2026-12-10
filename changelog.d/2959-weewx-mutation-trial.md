### Added (tests)

- **WeeWX tests from a Mull mutation trial** (tests, docs, issue #2959): 11 new cases kill 24 mutants that survived a Mull run on the WeeWX driver (factory bounds, the current-block parser, dew point scaling, observation-time fallbacks, absent sensors, per-sensor ages, HTTP 400, the NotConnected text and the poll's log lines). The mutation score on the WeeWX code went from 79.5% to 88.4%. `docs/development.md` describes how to run Mull on one vendor.
