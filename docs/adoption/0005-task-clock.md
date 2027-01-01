# Task clock: adoption

The roster of [decision 0005](../decisions/0005-task-clock.md). It is kept out of the record so a PR that
adds or changes a row needs no `ADR authorized` comment; `scripts/check_docs_drift.py` check 23
compares it with the code.

## Adoption

The roster of drivers on the clock. It covers driver files; a protocol wrapper's I/O timeouts are not driver waits (rule 6). `scripts/check_docs_drift.py` check 23 fails when a driver names `TaskClock` without a row, or a row disagrees with its source.

Scan: `AlpacaCore/src/vendors/*/*_driver.cpp`
Symbol: `TaskClock`

| Driver | Source | State | Issue | Notes |
| --- | --- | --- | --- | --- |
| Sky-Watcher telescope | `AlpacaCore/src/vendors/skywatcher/skywatcher_telescope_driver.cpp` | adopted | #751, #917 | UTC anchors stay off the clock ([decision 0001](../decisions/0001-skywatcher-pointing-clock.md)); position model clock in #1405 |
| Celestron telescope | `AlpacaCore/src/vendors/celestron/celestron_telescope_driver.cpp` | adopted | #923 | |
| SynScan telescope | `AlpacaCore/src/vendors/synscan/synscan_telescope_driver.cpp` | adopted | #1403 | |
| iOptron telescope | `AlpacaCore/src/vendors/ioptron/ioptron_telescope_driver.cpp` | adopted | #1223, #1723 | the fault latch stamp (the decision 0009 staleness bound) and its probe interval |
| Bisque telescope | `AlpacaCore/src/vendors/bisque/bisque_telescope_driver.cpp` | adopted | #1162 | |
| Sky-Watcher SynLink switch | `AlpacaCore/src/vendors/skywatcher/skywatcher_synlink_switch_driver.cpp` | adopted | | the 1 s sensor poll (`util::PolledState`) waits on the clock |
| Celestron CGX telescope | `AlpacaCore/src/vendors/celestron/celestron_cgx_telescope_driver.cpp` | adopted | #1409, #1983 | continuity deadline and sleeps (#1404); UTC anchor elapsed time and host-discipline re-check (#1983); the GOTO correction lead, an elapsed time added to the UTC a correction aims at (rule 3); the UTC value stays on `system_clock` |
| ToupTek camera | `AlpacaCore/src/vendors/touptek/touptek_camera_driver.cpp` | adopted | #1268 | |
| Altair camera | `AlpacaCore/src/vendors/altair/altair_camera_driver.cpp` | adopted | #3924 | the clock is passed on to the ToupTek camera driver it is built on |
| ToupTek filter wheel | `AlpacaCore/src/vendors/touptek/touptek_filterwheel_driver.cpp` | adopted | #1268 | |
| Player One camera | `AlpacaCore/src/vendors/playerone/playerone_camera_driver.cpp` | adopted | #1279 | |
| Player One filter wheel | `AlpacaCore/src/vendors/playerone/playerone_filterwheel_driver.cpp` | adopted | #3253 | the Position cache age, its fault stamp (the decision 0009 staleness bound) and the loss stamp |
| QHY camera | `AlpacaCore/src/vendors/qhy/qhy_camera_driver.cpp` | adopted | #1386 | |
| QHY filter wheel | `AlpacaCore/src/vendors/qhy/qhy_filterwheel_driver.cpp` | adopted | #1386 | |
| QHY Q-Focuser | `AlpacaCore/src/vendors/qhy/qhy_focuser_driver.cpp` | adopted | #1310 | on the clock from its first slot |
| SVBONY camera | `AlpacaCore/src/vendors/svbony/svbony_camera_driver.cpp` | adopted | #1282 | |
| gphoto camera | `AlpacaCore/src/vendors/gphoto/gphoto_camera_driver.cpp` | adopted | #1282 | |
| ZWO camera | `AlpacaCore/src/vendors/zwo/zwo_camera_driver.cpp` | adopted | #1328 | |
| Astroasis focuser | `AlpacaCore/src/vendors/astroasis/astroasis_focuser_driver.cpp` | adopted | #1327 | on the clock from its first slot |
| Alnitak flat panel | `AlpacaCore/src/vendors/alnitak/alnitak_covercalibrator_driver.cpp` | adopted |  | on the clock from its first slot: state poll and the cover-move grace and time limit |
| Deep Sky Dad flat panel | `AlpacaCore/src/vendors/deepskydad/deepskydad_covercalibrator_driver.cpp` | adopted |  | on the clock from its first slot: state poll and the flap-move grace and time limit |
| Pegasus Astro Falcon Rotator v2 | `AlpacaCore/src/vendors/pegasusastro/pegasusastro_rotator_driver.cpp` | adopted |  | on the clock from its first slot: state poll, the move-start grace, the settle time and the link-loss stamp (decision 0009 rule 3) |
| Gemini focuser | `AlpacaCore/src/vendors/gemini/gemini_focuser_driver.cpp` | adopted | #1229 | on the clock from its first slot |
| Gemini flat panel | `AlpacaCore/src/vendors/gemini/gemini_flatpanel_driver.cpp` | adopted | #1255 | |
| Celestron focus motor | `AlpacaCore/src/vendors/celestron/celestron_focuser_driver.cpp` | adopted | #1320 | on the clock from its first slot |
| Celestron dew heater switch | `AlpacaCore/src/vendors/celestron/celestron_dew_heater_switch_driver.cpp` | adopted |  | on the clock from its first slot (the `PolledState` poll): its 2 s period, frame age and fault stamp |
| iOptron iGuider camera | `AlpacaCore/src/vendors/ioptron/ioptron_iguider_camera_driver.cpp` | adopted | | on the clock from its first slot; exposure, stall and first-frame deadlines |
| WandererAstro switch box | `AlpacaCore/src/vendors/wandererastro/wandererastro_box_switch_driver.cpp` | adopted | #730 | link-health timing |
| WandererAstro cover | `AlpacaCore/src/vendors/wandererastro/wandererastro_covercalibrator_driver.cpp` | adopted | #730 | link-health timing |
| WandererAstro filter wheel | `AlpacaCore/src/vendors/wandererastro/wandererastro_filterwheel_driver.cpp` | adopted | #730 | link-health timing |
| WandererAstro rotator | `AlpacaCore/src/vendors/wandererastro/wandererastro_rotator_driver.cpp` | adopted | #3251 | link-loss stamp (decision 0009 rule 3) |
| OnStep telescope | `AlpacaCore/src/vendors/onstep/onstep_telescope_driver.cpp` | adopted | #1378 | moved with its first slot (the MoveAxis re-send) |
| Rainbow Astro telescope | `AlpacaCore/src/vendors/rainbowastro/rainbowastro_telescope_driver.cpp` | adopted |  | injected through every factory; every wait, hold and deadline of the driver, and the wrapper's loss stamps |
| OnStep focuser | `AlpacaCore/src/vendors/onstep/onstep_focuser_driver.cpp` | adopted | #2223 | on the clock from its first slot (the `PolledState` poll): its period, frame age and fault stamp |
| OnStep rotator | `AlpacaCore/src/vendors/onstep/onstep_rotator_driver.cpp` | adopted | #2221 | on the clock from its first slot (the `PolledState` poll): its period, frame age and fault stamp |
| OnStep switch | `AlpacaCore/src/vendors/onstep/onstep_switch_driver.cpp` | adopted | #2222 | on the clock from its first slot (the `PolledState` poll): its period, frame age and fault stamp |
| ZWO telescope | `AlpacaCore/src/vendors/zwo/zwo_telescope_driver.cpp` | adopted | #1432, #1433 | telemetry, GOTO, pulse and control deadlines; UTC/LST and protocol timeouts stay off the clock |
| iOptron iEAF focuser | `AlpacaCore/src/vendors/ioptron/ioptron_ieaf_focuser_driver.cpp` | adopted | #1590 | status cache age |
| iOptron iEFW filter wheel | `AlpacaCore/src/vendors/ioptron/ioptron_filterwheel_driver.cpp` | adopted | #1723 | status cache age and its fault stamp (the decision 0009 staleness bound) |
| iOptron iFR focuser | `AlpacaCore/src/vendors/ioptron/ioptron_ifr_focuser_driver.cpp` | adopted | #2002 | status cache age, its fault stamp (the decision 0009 staleness bound) and the move hold |
| iOptron iFR rotator | `AlpacaCore/src/vendors/ioptron/ioptron_ifr_rotator_driver.cpp` | adopted | #2002 | status cache age, its fault stamp (the decision 0009 staleness bound) and the move hold |
| PrimaLuceLab focuser | `AlpacaCore/src/vendors/primalucelab/primalucelab_focuser_driver.cpp` | adopted |  | status and temperature cache ages, the status fault stamp (the decision 0009 staleness bound), the move hold and the link-loss stamp (decision 0009 rule 3) |
| PrimaLuceLab ARCO rotator | `AlpacaCore/src/vendors/primalucelab/primalucelab_rotator_driver.cpp` | adopted |  | status cache age, its fault stamp (the decision 0009 staleness bound), the move hold, the settle window and the link-loss stamp (decision 0009 rule 3) |
| PrimaLuceLab ECCO2 observing conditions | `AlpacaCore/src/vendors/primalucelab/primalucelab_ecco_driver.cpp` | adopted |  | the 2 s poll wait, `TimeSinceLastUpdate`, the read spacing between `#GW!`s on one link, the fault stamp (the decision 0009 staleness bound) and the link-loss stamp (decision 0009 rule 3); the `#GW!` reply deadline and the spacing wait before each handshake read of a new link are wire time in `primalucelab_ecco_protocol_wrapper.cpp` (rule 6) |
| SVBONY SV241 switch | `AlpacaCore/src/vendors/svbony/svbony_sv241_switch_driver.cpp` | adopted |  | the 2 s poll wait, the Connect's boot and warm-up retry waits, a write's read-back retry waits, the fault stamp (the decision 0009 staleness bound) and the link-loss stamp (decision 0009 rule 3) |
| SVBONY SV242 focuser | `AlpacaCore/src/vendors/svbony/svbony_sv242_focuser_driver.cpp` | adopted |  | the poll wait, the still-motor bound of a move, the temperature period and the link-loss stamp; the handshake and reply timeouts stay in the wire wrapper (rule 6) |
| PrimaLuceLab ALTO cover motor | `AlpacaCore/src/vendors/primalucelab/primalucelab_alto_driver.cpp`, `AlpacaCore/src/vendors/primalucelab/primalucelab_unit.h` | adopted |  | on the clock from its first slot: state poll, the cover-move start grace and time limit, and the decision 0009 staleness bound (`PolledState`) |
| PrimaLuceLab GIOTTO flat panel | `AlpacaCore/src/vendors/primalucelab/primalucelab_giotto_driver.cpp`, `AlpacaCore/src/vendors/primalucelab/primalucelab_unit.h` | adopted |  | on the clock from its first slot: state poll, the decision 0009 staleness bound (`PolledState`) and the link-loss stamp (decision 0009 rule 3) |
| ZWO EAF focuser | `AlpacaCore/src/vendors/zwo/zwo_focuser_driver.cpp` | adopted | #1666 | status cache age and its fault stamp (the decision 0009 staleness bound) |
| ZWO dew heater switch | `AlpacaCore/src/vendors/zwo/zwo_switch_driver.cpp` | adopted | #1667 | heater read cache age and its fault stamp (the decision 0009 staleness bound) |
| ZWO EFW filter wheel | `AlpacaCore/src/vendors/zwo/zwo_filterwheel_driver.cpp` | adopted | #1668 | Position cache age and its fault stamp (the decision 0009 staleness bound), and the 30 s move deadline (#3920) |
| ZWO CAA rotator | `AlpacaCore/src/vendors/zwo/zwo_rotator_driver.cpp` | adopted | #1668 | status cache age and its fault stamp (the decision 0009 staleness bound) |
| WeeWX observing conditions | `AlpacaCore/src/vendors/weewx/weewx_observingconditions_driver.cpp` | adopted | #2085, #1984 | feed poll interval wait (#2085) and its fault stamp (the decision 0009 staleness bound, #1984) |
| OpenWeather and Open-Meteo observing conditions | `AlpacaCore/src/core/util/http_weather_driver.cpp`, `AlpacaCore/src/vendors/openweather/openweather_observingconditions_driver.cpp`, `AlpacaCore/src/vendors/openmeteo/openmeteo_observingconditions_driver.cpp` | adopted | #3195 | reply poll interval wait and its fault stamp (the decision 0009 staleness bound), as WeeWX |
| Allsky camera observing conditions | `AlpacaCore/src/vendors/allsky/allsky_observingconditions_driver.cpp` | adopted | #3761 | image poll interval wait and its fault stamp (the decision 0009 staleness bound), as WeeWX; the frame ages, the 5-minute compare age and the sun check also run on the clock (wall time read at Connect and at each poll, then advanced by the task clock) |
| Conditions safety monitor | `AlpacaCore/src/vendors/conditions/conditions_safetymonitor_driver.cpp` | adopted | #3631 | on the clock from its first slot: the source poll interval wait and the hold-off (the time every rule has held), so a wall-clock step neither ends the hold-off early nor makes it negative |
| remotealpaca observing conditions | `AlpacaCore/src/vendors/remotealpaca/remotealpaca_observingconditions_driver.cpp`, `AlpacaCore/src/vendors/remotealpaca/upstream_proxy.h` | adopted | #1753 | upstream poll period wait, the wait for the upstream's Connecting, the fault stamp (the decision 0009 staleness bound) and the snapshot age; the Connecting wait and the poll's clock are held by the vendor's shared `UpstreamProxy` |
| remotealpaca safety monitor | `AlpacaCore/src/vendors/remotealpaca/remotealpaca_safetymonitor_driver.cpp` | adopted | #1753 | as the observing conditions row, through the vendor's shared `UpstreamProxy` (`upstream_proxy.h`) |
| remotealpaca rotator | `AlpacaCore/src/vendors/remotealpaca/remotealpaca_rotator_driver.cpp` | adopted | #1753, #2708 | as the observing conditions row, through the vendor's shared `UpstreamProxy` (`upstream_proxy.h`); `DeviceState`'s `TimeStamp` is the frame's age on the task clock |
| remotealpaca filter wheel | `AlpacaCore/src/vendors/remotealpaca/remotealpaca_filterwheel_driver.cpp` | adopted | #1753, #2706 | as the observing conditions row, through the vendor's shared `UpstreamProxy` (`upstream_proxy.h`) |
| remotealpaca switch | `AlpacaCore/src/vendors/remotealpaca/remotealpaca_switch_driver.cpp` | adopted | #1753, #2709 | as the observing conditions row, through the vendor's shared `UpstreamProxy` (`upstream_proxy.h`); `DeviceState`'s `TimeStamp` is the frame's age on the task clock |
| remotealpaca telescope | `AlpacaCore/src/vendors/remotealpaca/remotealpaca_telescope_driver.cpp` | adopted | #1753, #2710 | as the observing conditions row, through the vendor's shared `UpstreamProxy` (`upstream_proxy.h`); `DeviceState`'s `TimeStamp` and `SiderealTime` advance by the frame's age on the task clock, and `UTCDate` by the task-clock time since it was read or written (`util::UtcOffset`, [decision 0014](0014-utc-offset.md)); the per-axis MoveAxis cap waits its 60 s window and its verified stop's 250 ms polls on it |
| remotealpaca focuser | `AlpacaCore/src/vendors/remotealpaca/remotealpaca_focuser_driver.cpp` | adopted | #1753, #2707 | as the observing conditions row, through the vendor's shared `UpstreamProxy` (`upstream_proxy.h`); `DeviceState`'s `TimeStamp` is the frame's age on the task clock |
| remotealpaca camera | `AlpacaCore/src/vendors/remotealpaca/remotealpaca_camera_driver.cpp` | adopted | #1753, #2703 | as the observing conditions row, through the vendor's shared `UpstreamProxy` (`upstream_proxy.h`); `DeviceState`'s `TimeStamp` is the frame's age on the task clock, through the camera base's `device_state_age()` |
| remotealpaca dome | `AlpacaCore/src/vendors/remotealpaca/remotealpaca_dome_driver.cpp` | adopted | #1753, #2705 | as the observing conditions row, through the vendor's shared `UpstreamProxy` (`upstream_proxy.h`); `DeviceState`'s `TimeStamp` is the frame's age on the task clock |
| remotealpaca cover calibrator | `AlpacaCore/src/vendors/remotealpaca/remotealpaca_covercalibrator_driver.cpp` | adopted | #1753, #2704 | as the observing conditions row, through the vendor's shared `UpstreamProxy` (`upstream_proxy.h`) |
| Player One thermal switch | `AlpacaCore/src/vendors/playerone/playerone_switch_driver.cpp` | adopted | #2088, #3253 | status cache age, its fault stamp (the decision 0009 staleness bound) and the loss stamp |
| ToupTek AAF focuser | `AlpacaCore/src/vendors/touptek/touptek_focuser_driver.cpp` | adopted | #3253 | status cache age, its fault stamp (the decision 0009 staleness bound) and the loss stamp |
| ToupTek thermal switch | `AlpacaCore/src/vendors/touptek/touptek_thermal_switch_driver.cpp` | adopted | #3253 | status cache age, its fault stamp (the decision 0009 staleness bound) and the loss stamp |
| Gemini PDH switch | `AlpacaCore/src/vendors/gemini/gemini_pdh_switch_driver.cpp` | adopted | #1987 | fault stamp (the decision 0009 staleness bound) |
| iOptron iMate PowerBox switch | `AlpacaCore/src/vendors/ioptron/ioptron_switch_driver.cpp` | adopted | #2722 | the soft-PWM period waits, in `util::SoftPwmPorts` ([decision 0027](../decisions/0027-gpio-soft-pwm-composition.md)); the factory's test overload takes the clock |
| ToupTek StellaVita switch | `AlpacaCore/src/vendors/touptek/touptek_switch_driver.cpp` | adopted | #2722 | as the iMate row |
| Jackery safety monitor | `AlpacaCore/src/vendors/jackery/jackery_safetymonitor_driver.cpp` | adopted | #3345 | on the clock from its first slot (the `PolledState` poll): its period, frame age, fault stamp and link-loss stamp; the shared link reuses a reply younger than 2 s on this clock |
| Jackery switch | `AlpacaCore/src/vendors/jackery/jackery_switch_driver.cpp` | adopted | #3345 | on the clock from its first slot (the `PolledState` poll): its period, frame age, fault stamp and link-loss stamp; the shared link reuses a reply younger than 2 s on this clock |
