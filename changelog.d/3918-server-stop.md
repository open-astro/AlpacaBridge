### Fixed
- **Shutdown during a web-UI restart ends the process and stops the hardware** (AlpacaHTTP, issue #3918): when the service was stopped while a restart from the web UI was in progress, the restart could start the server again. The process then did not end, or it ended before the drivers sent their motor stops. The shutdown now waits for the restart, and no start follows it.
- **A slow image download no longer delays a stop or a restart** (AlpacaHTTP, issue #3918): the stop waited until the client had the whole image, which can take minutes. A response still in progress 2 s after the stop begins is now ended, and a request that has not arrived in full is closed at once. A short reply still goes out.
- **MoveAxis time limits stay active until the last request ends** (AlpacaHTTP, issue #3918): a stop ended the thread that stops a MoveAxis with a silent client first, while requests could still run.
- **Remote Alpaca devices: a command does not go out after a Disconnect** (AlpacaCore, issue #3918): a command that waited behind another one could still reach the other server after the Disconnect, or after the next Connect. It now gets `NotConnected`. AbortSlew, Halt, HaltCover, AbortExposure, StopExposure, MoveAxis at rate 0 and CancelAsync still go out.
- **HTTP requests to other servers: the timeout covers the name lookup** (AlpacaCore, issue #3918): when the name server did not answer, a Remote Alpaca, WeeWX, OpenWeather or allsky request waited for the system resolver (often 10 s or more) instead of its own timeout.

### Added (tests)
- **Server stop, queued command and name lookup cases** (issue #3918): the final stop before, during and after a restart, slow clients at a stop, every Remote Alpaca command around a Disconnect, and lookups that never answer.
