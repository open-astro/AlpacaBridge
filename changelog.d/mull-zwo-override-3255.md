### Fixed (tooling)

- **ZWO rows of the weekly Mull run build with clang 18**, CI, refs #3255. `ZWOCAASDKWrapper::enumerate_rotators()` in `zwo_caa_wrapper.h` overrode a virtual of `ZWOCAASDK` without `override`, which clang 18 rejects under `-Werror=inconsistent-missing-override`. It now says `override`. GCC, the normal CI compiler, compiles it the same.
