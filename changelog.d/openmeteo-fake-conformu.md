### Changed (CI)

- **Open-Meteo in the fake ConformU run** (AlpacaCore, vendor `openmeteo`): the `fake_http_client.h` row of `scripts/conformu_fake_runs.tsv` was `pending`; it is now `run`, with its arm64 report at `AlpacaCore/conformu/OpenMeteo/Fake/Fake-observingconditions-fake_http_client-Linux-arm64.txt`. Test-only, no production change.
