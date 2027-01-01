# Shared serial auto-detect scan

[Decision 0029](../decisions/0029-shared-auto-detect-scan.md) tracks each serial scan.
The adapter rows check the shared entry point. Each driver row checks its call to the adapter.

## Adoption

Scan: `AlpacaCore/src/vendors/**`
Symbol: `scan_serial_ports`

| Driver | Symbol | Source | State | Issue | Notes |
| --- | --- | --- | --- | --- | --- |
| PrimaLuceLab adapter |  | `AlpacaCore/src/vendors/primalucelab/primalucelab_scan.h` | adopted | #3580 |  |
| PrimaLuceLab Focuser and ARCO | `scan_primaluce_ports` | `AlpacaCore/src/vendors/primalucelab/primalucelab_protocol_wrapper.cpp` | adopted | #3580 |  |
| PrimaLuceLab ALTO | `scan_primaluce_ports` | `AlpacaCore/src/vendors/primalucelab/primalucelab_alto_link.cpp` | adopted | #3580 |  |
| PrimaLuceLab GIOTTO | `scan_primaluce_ports` | `AlpacaCore/src/vendors/primalucelab/primalucelab_giotto_link.cpp` | adopted | #3580 |  |
| PrimaLuceLab ECCO | `scan_primaluce_ports` | `AlpacaCore/src/vendors/primalucelab/primalucelab_ecco_driver.cpp` | adopted | #3580 |  |
| WandererAstro adapter |  | `AlpacaCore/src/vendors/wandererastro/wandererastro_serial_scan.h` | adopted | #3580 |  |
| WandererAstro cover | `scan_ports` | `AlpacaCore/src/vendors/wandererastro/wandererastro_protocol_wrapper.cpp` | adopted | #3580 |  |
| WandererAstro rotator | `scan_ports` | `AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_protocol_wrapper.cpp` | adopted | #3580 |  |
| WandererAstro filter wheel | `scan_ports` | `AlpacaCore/src/vendors/wandererastro/wandererastro_filterwheel_protocol_wrapper.cpp` | adopted | #3580 |  |
| WandererAstro box | `scan_ports` | `AlpacaCore/src/vendors/wandererastro/wandererastro_box_protocol_wrapper.cpp` | adopted | #3580 |  |
| Rainbow Astro adapter |  | `AlpacaCore/src/vendors/rainbowastro/rainbowastro_protocol_wrapper.cpp` | adopted | #3580 |  |
| Rainbow Astro telescope | `scan_rainbowastro_mounts` | `AlpacaCore/src/vendors/rainbowastro/rainbowastro_telescope_driver.cpp` | adopted | #3580 |  |
| Gemini focuser |  | `AlpacaCore/src/vendors/gemini/gemini_protocol_wrapper.cpp` | adopted | #3580 |  |
| Gemini flat panel |  | `AlpacaCore/src/vendors/gemini/gemini_flatpanel_protocol_wrapper.cpp` | adopted | #3580 |  |
| Gemini PDH |  | `AlpacaCore/src/vendors/gemini/gemini_pdh_protocol_wrapper.cpp` | adopted | #3580 |  |
| iOptron iEAF |  | `AlpacaCore/src/vendors/ioptron/ioptron_ieaf_protocol_wrapper.cpp` | adopted | #3580 |  |
| iOptron iEFW |  | `AlpacaCore/src/vendors/ioptron/ioptron_iefw_protocol_wrapper.cpp` | adopted | #3580 |  |
| iOptron iFR |  | `AlpacaCore/src/vendors/ioptron/ioptron_ifr_protocol_wrapper.cpp` | adopted | #3580 |  |
| iOptron mount |  | `AlpacaCore/src/vendors/ioptron/ioptron_protocol_wrapper.cpp` | adopted | #3580 |  |
| QHY CFW3 |  | `AlpacaCore/src/vendors/qhy/qhy_cfw3_protocol_wrapper.cpp` | adopted | #3580 |  |
| QHY Q-Focuser |  | `AlpacaCore/src/vendors/qhy/qhy_qfocuser_protocol_wrapper.cpp` | adopted | #3580 |  |
| SVBONY SV241 |  | `AlpacaCore/src/vendors/svbony/svbony_sv241_switch_driver.cpp` | adopted | #3580 |  |
| SVBONY SV242 |  | `AlpacaCore/src/vendors/svbony/svbony_sv242_protocol_wrapper.cpp` | adopted |  |  |
| Celestron dew heater |  | `AlpacaCore/src/vendors/celestron/celestron_dew_heater_scan.cpp` | adopted | #3580 |  |
| Alnitak flat panel |  | `AlpacaCore/src/vendors/alnitak/alnitak_protocol_wrapper.cpp` | adopted |  |  |
| Deep Sky Dad flat panel |  | `AlpacaCore/src/vendors/deepskydad/deepskydad_flatpanel_protocol_wrapper.cpp` | adopted | #3580 |  |
| Pegasus Astro Falcon Rotator v2 |  | `AlpacaCore/src/vendors/pegasusastro/pegasusastro_falcon_protocol_wrapper.cpp` | adopted |  |  |
| Celestron NexStar |  | `AlpacaCore/src/vendors/celestron/celestron_protocol_wrapper.cpp` | adopted | #3580 |  |
| SynScan |  | `AlpacaCore/src/vendors/synscan/synscan_protocol_wrapper.cpp` | adopted | #3580 |  |
| OnStep |  | `AlpacaCore/src/vendors/onstep/onstep_protocol_wrapper.cpp` | adopted | #3580 |  |
| Sky-Watcher |  | `AlpacaCore/src/vendors/skywatcher/skywatcher_protocol_wrapper.cpp` | adopted | #3582 |  |
| ZWO mount |  | `AlpacaCore/src/vendors/zwo/zwo_mount_protocol_wrapper.cpp` | adopted | #3583 |  |
