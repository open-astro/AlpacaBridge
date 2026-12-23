### Fixed
- **iOptron telescope: `SiteLatitude` and `SiteLongitude` no longer answer a site that the mount did not take** (AlpacaCore). At Connect the driver sends the configured site to the mount. When a site command failed three times, the driver logged a warning but still answered the configured value for up to one minute, and used it for the altitude limit and for Alt/Az slews. The mount points by its own site. The driver now reads the site from the mount again and answers that, as the OnStep and ZWO drivers do. Not tested on hardware.

### Fixed (tests)
- **The iOptron case "a site command that fails three times is given up and the body goes on" waits for the end of the clock sync** (AlpacaCore tests). It read the site when the clock sync had sent its commands but had not yet stored the site, so it failed at times in CI (run 51282144160). Two cases of a client `UTCDate` write during a clock sync now wait for the same end before they read the time.
- **The shared scenario for a slow MoveAxis whose stops are all lost is skipped for Rainbow Astro** (issue #3905): that mount answers no stop, so the driver cannot see a lost one, as for iOptron, ZWO AM and OnStep.
