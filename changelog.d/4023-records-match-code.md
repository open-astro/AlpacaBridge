### Changed (docs)

- **Decision records 0009 and 0028 and the shared Park rule say what the drivers do** (issue #4023): 0009 now says that a stop is still sent on a faulted link, that `SensorDescription` answers on a lost link, and that a Connect refused because another entry holds the link keeps the fault text. 0028 gives the correct reason for its private D-Bus connection. The rule for a Park that stops short points at the ZWO AM5N exception. Records 0028 (Bluetooth LE through BlueZ) and 0029 (shared serial auto-detect scan) are now accepted. No behaviour changes.
