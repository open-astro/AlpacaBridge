### Fixed (tooling)
- **CodeQL reports no findings in the vendored SDKs again** (CI): `paths-ignore` does not cover a vendored header that our sources include, so `external/stb` raised 13 alerts in code scanning. `codeql.yml` now drops every result under `AlpacaCore/external/` from the SARIF before it uploads it.
