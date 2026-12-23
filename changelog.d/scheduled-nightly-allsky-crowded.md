### Fixed (CI)

- **The arm64 ASan + UBSan nightly passes the allsky crowded-frame case again** (#3942, nightly 51030945354): its Connect of a 1600 x 1600 frame missed the test's 30 s wait under the sanitizers, even when rerun alone. The allsky tests' wait is now a 300 s bound, which a passing case never reaches.
