### Fixed

- **Allsky camera: a client that reconnects often now gets CloudCover** (issue #3865). Every Connect and Disconnect cleared the star positions, so a client that reconnects more often than every 5 minutes (OpenAstroAra does) never had a frame 5 minutes older to compare with, and CloudCover stayed ValueNotSet all night. A reconnect now drops only the held reading and its HTTP validators; the star positions keep their times, so the compare still needs a frame 5 real minutes older. A lost camera still starts over.
