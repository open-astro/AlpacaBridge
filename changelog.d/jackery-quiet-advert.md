### Fixed

- **Jackery: a clearer refusal when the unit's wireless is asleep**, Jackery driver. A unit whose Bluetooth sends its serial but not the data a connection needs is now reported as heard, with a hint to check the Wi-Fi/Bluetooth icon on its screen, instead of "not found". The scan listens for 30 s instead of 10 s, and the not-found text also names that icon. Covered by `AlpacaCore/tests/test_jackery_link.cpp` and `AlpacaCore/tests/test_jackery_bluez_link.cpp`.
