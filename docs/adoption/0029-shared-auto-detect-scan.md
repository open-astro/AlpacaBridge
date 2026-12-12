# Shared auto-detect scan: adoption

The roster of [decision 0029](../decisions/0029-shared-auto-detect-scan.md). It is kept out of the record so a PR that
adds or changes a row needs no `ADR authorized` comment; `scripts/check_docs_drift.py` check 23
compares it with the code.

## Adoption

The roster of serial auto-detect scans that call `util::scan_serial_ports()`. `scripts/check_docs_drift.py` check 23 holds it to the code.

Scan: `AlpacaCore/src/vendors/*/*.cpp`
Symbol: `scan_serial_ports`

| Driver | Symbol | Source | State | Issue | Notes |
| --- | --- | --- | --- | --- | --- |
| PrimaLuceLab focuser, ALTO and GIOTTO | | `AlpacaCore/src/vendors/primalucelab/primalucelab_transport.cpp` | adopted | #3580 | `detail::scan_ports` is now an adapter over the shared scan; its `ScanSpec` callers are unchanged |
| PrimaLuceLab ECCO | | `AlpacaCore/src/vendors/primalucelab/primalucelab_ecco_driver.cpp` | adopted | #3580 | raw filter `ecco_raw_node_matches()` |
| WandererAstro cover | `scan_wanderer_ports` | `AlpacaCore/src/vendors/wandererastro/wandererastro_protocol_wrapper.cpp` | adopted | #3580 | through `wandererastro_serial_scan.h`, the one Wanderer adapter (CH340 by-id tokens, placeholder `PortInfo`); now concurrent and walks `ttyACM` too |
| WandererAstro box | `scan_wanderer_ports` | `AlpacaCore/src/vendors/wandererastro/wandererastro_box_protocol_wrapper.cpp` | adopted | #3580 | through `wandererastro_serial_scan.h`, the one Wanderer adapter (CH340 by-id tokens, placeholder `PortInfo`); now concurrent and walks `ttyACM` too |
| WandererAstro filter wheel | `scan_wanderer_ports` | `AlpacaCore/src/vendors/wandererastro/wandererastro_filterwheel_protocol_wrapper.cpp` | adopted | #3580 | through `wandererastro_serial_scan.h`, the one Wanderer adapter (CH340 by-id tokens, placeholder `PortInfo`); now concurrent and walks `ttyACM` too |
| WandererAstro rotator | `scan_wanderer_ports` | `AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_protocol_wrapper.cpp` | adopted | #3580 | through `wandererastro_serial_scan.h`, the one Wanderer adapter (CH340 by-id tokens, placeholder `PortInfo`); now concurrent and walks `ttyACM` too |
| Gemini focuser | | `AlpacaCore/src/vendors/gemini/gemini_protocol_wrapper.cpp` | planned | #3580 | |
| Gemini flat panel | | `AlpacaCore/src/vendors/gemini/gemini_flatpanel_protocol_wrapper.cpp` | planned | #3580 | keeps `recall_serial_location` before the scan |
| Gemini PDH | | `AlpacaCore/src/vendors/gemini/gemini_pdh_protocol_wrapper.cpp` | planned | #3580 | keeps `recall_serial_location` before the scan |
| iOptron iEAF | | `AlpacaCore/src/vendors/ioptron/ioptron_ieaf_protocol_wrapper.cpp` | planned | #3580 | |
| iOptron iEFW | | `AlpacaCore/src/vendors/ioptron/ioptron_iefw_protocol_wrapper.cpp` | planned | #3580 | |
| iOptron iFR | | `AlpacaCore/src/vendors/ioptron/ioptron_ifr_protocol_wrapper.cpp` | planned | #3580 | |
| iOptron mount | | `AlpacaCore/src/vendors/ioptron/ioptron_protocol_wrapper.cpp` | planned | #3580 | serial scan only; sequential today; the subnet scan stays |
| QHY CFW3 | | `AlpacaCore/src/vendors/qhy/qhy_cfw3_protocol_wrapper.cpp` | planned | #3580 | boot timeout captured by the probe closure |
| QHY Q-Focuser | | `AlpacaCore/src/vendors/qhy/qhy_qfocuser_protocol_wrapper.cpp` | planned | #3580 | |
| SVBONY SV241 | | `AlpacaCore/src/vendors/svbony/svbony_sv241_switch_driver.cpp` | planned | #3580 | task clock and probe-restart record captured by the probe closure |
| Celestron dew heater | | `AlpacaCore/src/vendors/celestron/celestron_dew_heater_scan.cpp` | planned | #3580 | |
| Deep Sky Dad flat panel | | `AlpacaCore/src/vendors/deepskydad/deepskydad_flatpanel_protocol_wrapper.cpp` | planned | #3580 | |
| Celestron NexStar | | `AlpacaCore/src/vendors/celestron/celestron_protocol_wrapper.cpp` | planned | #3580 | sequential today |
| SynScan | | `AlpacaCore/src/vendors/synscan/synscan_protocol_wrapper.cpp` | planned | #3580 | sequential today |
| OnStep | | `AlpacaCore/src/vendors/onstep/onstep_protocol_wrapper.cpp` | planned | #3580 | sequential today; DTR waits move into the probe closure |
| Sky-Watcher | | `AlpacaCore/src/vendors/skywatcher/skywatcher_protocol_wrapper.cpp` | planned | #3582 | two-baud probe and interleaved raw order to decide |
| ZWO mount | | `AlpacaCore/src/vendors/zwo/zwo_mount_protocol_wrapper.cpp` | planned | #3583 | raw-only-as-fallback and Wi-Fi TCP probe to decide |
