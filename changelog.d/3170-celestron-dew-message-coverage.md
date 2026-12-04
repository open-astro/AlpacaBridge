### Changed
- **Test the dew heater's transport-error rename directly** (Celestron dew heater, refs #3170, #3174): `dew_heater_message()` moved into an internal `detail` namespace so unit cases cover the in-text rename that only the racing-disconnect stress case reached, and only by chance; the full-coverage gate failed intermittently on it. Behaviour is unchanged.
