### Fixed

- **Nightly optimized build: Jackery test helpers no longer trip GCC 13**, tests only. The nightly Release build with GCC 13 failed on a false `-Warray-bounds` in `FakeJackeryUnit::reply_frames_locked()` and a false `-Wstringop-overflow` in the advert encoders of `fake_jackery_ble.h` and `test_jackery_protocol.cpp` (both are errors under `-Werror`). The helpers now build the same bytes without the `vector::insert` patterns GCC 13 misreads. No driver code changes.
