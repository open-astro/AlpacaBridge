### Added
- **Celestron Smart DewHeater Controller 2x switch** (AlpacaCore, AlpacaHTTP): a 16-switch Alpaca Switch driver for the Celestron Smart DewHeater Controller 2x (item 94035) over USB, with manual and automatic heater modes per port, a 2 s polled state, link-loss handling per decision 0009, auto-detect by the controller's `0xBB` AUX identity (it shares the CGX's `15a2:a50f` USB ID, so descriptors alone cannot identify it), a web UI entry, and a refusal of the 4x at connect; the command protocol is verified on hardware.

### Added (tests)
- **Celestron dew heater tests** (AlpacaCore): codec, fake controller, driver, auto-detect, catalog and contract sweep, stress registration and fake ConformU coverage for the dew heater switch.
