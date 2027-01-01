# Serial port ownership: adoption

The roster of [decision 0017](../decisions/0017-serial-port-ownership.md). It is kept out of the record so a PR that
adds or changes a row needs no `ADR authorized` comment; `scripts/check_docs_drift.py` check 23
compares it with the code.

## Adoption

`scripts/check_docs_drift.py` check 23 holds this roster to the code: an `adopted` row fails when none of its sources names `SerialLink`, and a scanned wrapper that names it without a row fails too. [#1448](https://github.com/open-astro/AlpacaBridge/issues/1448) ported the `stable/5.0` wrappers to `main` and converted the `main`-only Celestron CGX wrapper. The SynScan handset probe has its own row because it sits outside the scan.

Scan: `AlpacaCore/src/vendors/*/*_protocol_wrapper.cpp`
Symbol: `SerialLink`

| Driver | Source | State | Issue | Notes |
| --- | --- | --- | --- | --- |
| Celestron NexStar | `AlpacaCore/src/vendors/celestron/celestron_protocol_wrapper.cpp` | adopted | #1448 | Ported from #1435 |
| Celestron CGX mount, AUX focuser | `AlpacaCore/src/vendors/celestron/celestron_cgx_protocol_wrapper.cpp` | adopted | #1448 | `main` only; one owner name per device; `SerialExclusive::Required`; keeps its link across a logical disconnect ([decision 0011](../decisions/0011-cgx-logical-reference-continuity.md) rule 1) |
| Celestron dew heater | `AlpacaCore/src/vendors/celestron/celestron_dew_heater_scan.cpp` | adopted |  | auto-detect probe: a Probe claim with owner `Celestron dew heater`; ports another device holds are skipped unopened |
| Alnitak flat panel | `AlpacaCore/src/vendors/alnitak/alnitak_protocol_wrapper.cpp` | adopted |  | Opens its probe and link with `SerialLink` from the start; keeps its link across a logical disconnect |
| Deep Sky Dad flat panel | `AlpacaCore/src/vendors/deepskydad/deepskydad_flatpanel_protocol_wrapper.cpp` | adopted |  | Opens its probe and link with `SerialLink` from the start |
| Pegasus Astro Falcon Rotator v2 | `AlpacaCore/src/vendors/pegasusastro/pegasusastro_falcon_protocol_wrapper.cpp` | adopted |  | Opens its probe and link with `SerialLink` from the start |
| Gemini focuser, flat panel, PDH | `AlpacaCore/src/vendors/gemini/gemini_protocol_wrapper.cpp`, `AlpacaCore/src/vendors/gemini/gemini_flatpanel_protocol_wrapper.cpp`, `AlpacaCore/src/vendors/gemini/gemini_pdh_protocol_wrapper.cpp` | adopted | #1448 | Ported from #1435 |
| iOptron mount, iEAF, iEFW | `AlpacaCore/src/vendors/ioptron/ioptron_protocol_wrapper.cpp`, `AlpacaCore/src/vendors/ioptron/ioptron_ieaf_protocol_wrapper.cpp`, `AlpacaCore/src/vendors/ioptron/ioptron_iefw_protocol_wrapper.cpp` | adopted | #1448 | Ported from #1435; replaces the #995 exclusive hold |
| iOptron iFR focuser-rotator | `AlpacaCore/src/vendors/ioptron/ioptron_ifr_protocol_wrapper.cpp` | adopted | #2002 | one `SerialLink` per unit, shared by the focuser and the rotator through `IfrLink::acquire()` under one owner name (`iOptron iFR`); the second device joins the open session instead of claiming the port again |
| PrimaLuceLab focuser, ARCO, ALTO and GIOTTO | `AlpacaCore/src/vendors/primalucelab/primalucelab_protocol_wrapper.cpp`, `AlpacaCore/src/vendors/primalucelab/primalucelab_transport.cpp`, `AlpacaCore/src/vendors/primalucelab/primalucelab_unit.cpp`, `AlpacaCore/src/vendors/primalucelab/primalucelab_alto_link.cpp`, `AlpacaCore/src/vendors/primalucelab/primalucelab_giotto_link.cpp` | adopted |  | one `SerialLink` per focuser unit, shared by the focuser and the ARCO plugged into it through `PrimaLuceLink::acquire()` under one owner name (`PrimaLuceLab`); the second device joins the open session instead of claiming the port again. The `SerialLink` itself and the probe are in the shared request handling (`primalucelab_transport.cpp`). The ALTO cover motor and the GIOTTO flat panel each open their own port under their own owner name (`PrimaLuceLab ALTO`, `PrimaLuceLab GIOTTO`, rule 4), so the other scans skip a connected ALTO or GIOTTO and its own scan counts it without a probe |
| PrimaLuceLab ECCO2 wire | `AlpacaCore/src/vendors/primalucelab/primalucelab_ecco_protocol_wrapper.cpp` | adopted |  | `open_ecco_link()` opens the probe and the link through `SerialLink::open` under the owner name `PrimaLuceLab ECCO`; `ecco_read_all()` writes with `write_all` and reads with `read_until` |
| PrimaLuceLab ECCO2 | `AlpacaCore/src/vendors/primalucelab/primalucelab_ecco_driver.cpp` | adopted |  | its own `SerialLink` on the ECCO's own USB port under the owner name `PrimaLuceLab ECCO` (not the focuser's `PrimaLuceLab`), for the probe and the link; a port a connected ECCO holds keeps its index in the scan without a probe |
| SVBONY SV241 | `AlpacaCore/src/vendors/svbony/svbony_sv241_protocol_wrapper.cpp` | adopted |  | its own `SerialLink` under the owner name `SVBONY SV241`, for the probe and the link; a port a connected SV241 holds keeps its index in the scan without a probe |
| SVBONY SV242 | `AlpacaCore/src/vendors/svbony/svbony_sv242_protocol_wrapper.cpp` | adopted |  | its own `SerialLink` under the owner name `SVBONY SV242`, for the probe and the link; a port a connected SV242 holds keeps its index in the scan without a probe |
| OnStep | `AlpacaCore/src/vendors/onstep/onstep_protocol_wrapper.cpp` | adopted | #1448, #2223, #2221, #2222 | Ported from #1435; keeps `main`'s 0009 link loss (#1241, #1289); one `SerialLink` per controller, shared by the telescope, the focusers, the rotator (#2221) and the switch (#2222) through `OnStepProtocolWrapper::acquire()` under one owner name (`OnStep`, #2223); a later device joins the open link instead of claiming the port again |
| Rainbow Astro | `AlpacaCore/src/vendors/rainbowastro/rainbowastro_protocol_wrapper.cpp` | adopted |  | one `SerialLink` per entry (`Rainbow Astro mount` owner); scan probes are `SerialClaimKind::Probe` claims; no input flush (unsolicited frames are routed, never discarded) |
| QHY CFW3, Q-Focuser | `AlpacaCore/src/vendors/qhy/qhy_cfw3_protocol_wrapper.cpp`, `AlpacaCore/src/vendors/qhy/qhy_qfocuser_protocol_wrapper.cpp` | adopted | #1448 | Ported from #1435 |
| Sky-Watcher | `AlpacaCore/src/vendors/skywatcher/skywatcher_protocol_wrapper.cpp` | adopted | #1448 | Ported from #1435; keeps `main`'s 0009 link loss (#981) |
| SynScan | `AlpacaCore/src/vendors/synscan/synscan_protocol_wrapper.cpp` | adopted | #1448 | Ported from #1435 |
| SynScan handset probe | `AlpacaCore/include/alpacacore/util/synscan_handset_probe.h` | adopted | #1448 | Ported from #1435; outside the scan, so listed on its own |
| WandererAstro cover, box, filter wheel, rotator | `AlpacaCore/src/vendors/wandererastro/wandererastro_protocol_wrapper.cpp`, `AlpacaCore/src/vendors/wandererastro/wandererastro_box_protocol_wrapper.cpp`, `AlpacaCore/src/vendors/wandererastro/wandererastro_filterwheel_protocol_wrapper.cpp`, `AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_protocol_wrapper.cpp`, `AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp` | adopted | #1448 | Ported from #1435; the cover, box and filter wheel connected links open in the stream session (#2690) |
| ZWO mount | `AlpacaCore/src/vendors/zwo/zwo_mount_protocol_wrapper.cpp` | adopted | #1448 | Ported from #1435 |
