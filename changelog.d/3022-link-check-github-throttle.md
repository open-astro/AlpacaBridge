### Changed

- **The weekly link check spaces its requests to one host** (CI, issue #3022): the external-links step of `.github/workflows/link-check.yml` sends at most two requests to a host at a time, one second apart, and retries a failure up to three times from 10 s, because github.com answered bursts of page requests with `503 Service Unavailable` and failed the run with no broken link (#2629, #3022). No change to what counts as a broken link.
