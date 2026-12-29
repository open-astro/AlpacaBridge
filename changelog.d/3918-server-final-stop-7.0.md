### Fixed
- **Shutdown during a web-UI restart ends the process and stops the hardware** (AlpacaHTTP, issue #3918): when the service was stopped while a restart from the web UI was in progress, the restart could start the server again. The process then did not end, or it ended before the drivers sent their motor stops. The shutdown now waits for the restart, and no start follows it.
- **A slow image download no longer delays a shutdown** (AlpacaHTTP, issue #3918): when the service stopped, it waited until the client had the whole image, which can take minutes, so the system could end the process before the drivers sent their motor stops. An image still in progress 2 s after the shutdown begins is now ended. A short reply still goes out. A restart from the web UI still waits, and the client gets the whole image.
- **MoveAxis time limits stay active until the last request ends** (AlpacaHTTP, issue #3918): a stop or a restart first ended the thread that stops a MoveAxis with a silent client, while requests could still run. That thread now ends last. It also stops a slew whose client is silent for 30 s, so a slew can be stopped while a restart waits longer than that for a slow image.

### Added (tests)
- **Server stop cases** (issue #3918): the final stop before, during and after a restart, slow clients at a final stop and at a restart, and a SIGTERM around a restart.
