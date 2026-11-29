### Changed (docs)

- **Remote Alpaca: ConformU reports against the ASCOM Alpaca Simulators**, issue #1753. ConformU 4.6.0-rc.1 ran each remotealpaca proxied device against the ASCOM Alpaca Simulators 0.4.0 (OmniSim) through AlpacaBridge on the Raspberry Pi 5 rig, built from `main` at `19d9e4e0d`. The reports of the device types that passed with no errors, warnings, issues or timing misses are under `AlpacaCore/conformu/Remote Alpaca/OmniSim/`, and `SUPPORTED-DRIVERS.md` names them. A simulator is not hardware, so no supported-drivers row is added.
