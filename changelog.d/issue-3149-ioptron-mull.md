### Added (tests)
- **iOptron catalog configuration coverage** (AlpacaCore, issue #3149): verify configured and discovered mount connections, optics and site elevation, filter names, PowerBox port and PWM settings, and iGuider and iFR registration and configuration.
- Add weekly Mull shards for the iOptron catalog and iGuider V4L2 wrapper. Verify V4L2 poll retry, descriptor boundaries, and buffer cleanup on Linux ARM64.
- Verify the iEAF firmware value, handshake retry limit, and decoded direction and temperature against fake serial replies.
- Verify iFR rotator arrival across 0° and at the arrival tolerance, the last valid wire angle, and handling of truncated firmware replies.
- Verify iFR focuser connection checks, missing firmware, repeated Connect, and the motion hold after a motor stops short or the link reconnects.
