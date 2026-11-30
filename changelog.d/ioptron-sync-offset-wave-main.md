### Breaking changes

- **iOptron: a GOTO the Sync offset puts past a pole is refused** (iOptron telescope driver, issue #2995): SlewToCoordinates, SlewToCoordinatesAsync, SlewToTarget, SlewToTargetAsync, SlewToAltAz and SlewToAltAzAsync now throw `InvalidValue` from the call, before anything is sent, when the target Dec less the Sync Dec offset is past -90 or +90. A parked or otherwise gated mount still answers its state error first. Before, the mount slewed to the pole and the GOTO then failed 1 to 2 degrees short. **After upgrading:** a client that gets this error syncs again closer to the target, or reconnects to clear the offset, then slews.
- **iOptron: SideOfPier stays refused after only one site coordinate is written** (iOptron telescope driver, issue #3005): with no site known, a write of SiteLatitude alone (or SiteLongitude alone) no longer makes the site known, so SideOfPier keeps throwing `InvalidOperation` until the other coordinate is written or read from the mount. **After upgrading:** write both SiteLatitude and SiteLongitude.

### Fixed

- **iOptron: SlewToAltAz after a Sync lands on the sky point** (iOptron telescope driver, issue #3004): SlewToAltAz and SlewToAltAzAsync now take the Sync offset off the RA/Dec of the Alt/Az before the GOTO, as the equatorial GOTOs do. Before, the mount landed off by the Sync offset. Altitude and Azimuth still serve the mount's own `:GAC#` reply, without the offset.
- **iOptron: a half-written site no longer uses a longitude nobody set** (iOptron telescope driver, issue #3005): the driver keeps latitude and longitude known separately. A write of one coordinate leaves the other unknown, so its getter reads it from the mount instead of serving the constructor's 0.0, and SideOfPier, DestinationSideOfPier, the MoveAxis site refusal and the jog altitude floor do not use it; for SideOfPier, see Breaking changes.
- **iOptron: a GOTO past a pole does not move the mount** (iOptron telescope driver, issue #2995); see Breaking changes.

### Added (tests)

- **iOptron Sync offset GOTOs and half-written site** (issues #2995, #3004, #3005): fake-mount cases for a GOTO past the pole on all four slew initiators and on a parked mount, both SlewToAltAz forms after a Sync, and a latitude-only or longitude-only write.
