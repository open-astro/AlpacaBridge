### Changed (docs)

- **PrimaLuceLab ESATTO protocol notes: INDI's second calibration request**, closes #3313 and #3314. INDI now also starts a calibration on an LP away from its sensor with `CAL_STATUS` `exec`, and notes that the firmware keeps an aborted `exec` calibration running about 2 minutes. AlpacaBridge sends no `CAL_STATUS`, so the drivers do not change; the local protocol notes record it and the two tracked INDI files' baselines move to the reviewed commits.
