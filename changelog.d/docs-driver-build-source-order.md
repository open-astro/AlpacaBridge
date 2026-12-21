### Changed
- **`/driver-build` skill** (documentation): when the SDK is not in the repo, the skill now asks in order for a vendor SDK, the vendor's ASCOM driver, then vendor documentation, and only searches INDI/INDIGO when all three are missing. INDI/INDIGO code is used to understand the device only, never copied as is, with the ToupTek AFW homing bug (#3420) as the example.
