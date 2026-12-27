### Fixed (CI)

- **The weekly mutation run finishes again** (run 50470332417): the Bisque row 4 reached the 360-minute job limit, so no driver was compared with its baseline. It is now two rows, and so are the WandererAstro `wheel-1` and QHY `focuser-wire-1b` rows, which took 355 and 340 minutes.
- **A scheduled run that stops at a job time limit now opens its issue**: GitHub ends such a run as cancelled, and `scripts/scheduled_run_issue.py` ignored every cancelled run. It now reads the job's annotations, and a cancel by a person still changes nothing.
