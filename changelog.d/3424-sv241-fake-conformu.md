### Changed (CI)

- **SVBONY SV241 Pro in the fake ConformU run** (AlpacaCore, vendor `svbony`, issue #3424): the `fake_svbony_sv241.h` row of `scripts/conformu_fake_runs.tsv` was `pending`; it is now `run`, with its arm64 report at `AlpacaCore/conformu/SVBONY/Fake/Fake-switch-fake_svbony_sv241-Linux-arm64.txt`. The `ConformU fake` workflow now builds the power box option for this row. The fake server registers the SV241 and ECCO2 hosts under the vendor key that the run script uses. Test-only, no production change.
