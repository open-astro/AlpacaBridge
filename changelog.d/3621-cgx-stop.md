### Breaking changes
- **Celestron CGX (issue #3621)**: After a failed stop, enabling Tracking now reports the retained stop failure. Turning Tracking off remains available. **After upgrading:** Retry AbortSlew and wait for Slewing to return false without an error before enabling Tracking again.

### Fixed
- **Celestron CGX (issue #3621)**: Tracking, TrackingRate and Sync now wait for a stop worker to publish its result. This prevents intermittent Tracking failures after two idle AbortSlew calls over USB or SkyPortal Wi-Fi. For stop failures, see Breaking changes.
