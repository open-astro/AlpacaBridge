### Breaking changes

- **A Device API request that omits a parameter is refused, also when it sends `Value`** (AlpacaHTTP, issue #3922): the server took a field named `Value` in the body for any parameter that was missing, so `PUT focuser/0/move` with `Value=500` moved the focuser. That request now gets HTTP 400 with the name of the missing parameter. No Alpaca document describes the old form, and the web UI and the bridge's own clients do not use it. **After upgrading:** if a script of yours gets "Missing parameter", send each parameter under its ASCOM name, for example `Position=500`.

### Fixed

- **A missing parameter is no longer filled from an unrelated `Value` field** (AlpacaHTTP, issue #3922): see Breaking changes.
- **Setting Connected to false cancels a Connect that waits behind a running Disconnect** (AlpacaCore, issue #3922): the device connected again after the client's last request was to disconnect.
- **A device added while its predecessor is still closing is kept after a restart** (AlpacaHTTP, issue #3922): when a device was removed and added again at the same number, the end of the removal could delete the new device's stored entry and secrets.
- **LastExposureStartTime carries the milliseconds** (AlpacaHTTP, issue #3922): it was cut to whole seconds. Two requests at the same moment can also no longer mix their times.
- **Two log level changes at once leave the last one in the state file** (AlpacaHTTP, issue #3922): both wrote the same temporary file, so the file could be damaged or hold the other level after a restart.
- **The Wi-Fi page recovers when the system bus restarts** (AlpacaHTTP, issue #3922): every Wi-Fi request failed until the server was restarted. The server now opens a new connection.
- **An upstream device's own error numbers reach the client** (AlpacaHTTP, issue #3922): a proxied device's error from 0x501 to 0xFFF was reported as 0x500.
- **An invalid device number in a URL gets HTTP 400** (AlpacaHTTP, issue #3922): a negative number or a word got 404, where the Alpaca API asks for 400.
- **Commands to a Remote Alpaca device go out in the order they came in** (AlpacaCore, issue #3922): with several commands waiting, a later one could overtake an earlier one.
- **A lost link keeps the fault that caused it** (AlpacaCore, issue #3922): when a request found the loss first, the next poll could log "Communications restored" for the lost link and drop the reason. This applies to every device that uses the shared state poll.
- **A Remote Alpaca telescope axis stopped in an emergency is no longer treated as moving** (AlpacaCore, issue #3922): when the time limit of a MoveAxis could not start, the driver stopped the axis but still counted it as its own move and sent more stops later.
- **A Remote Alpaca switch whose CanAsync could not be read reports its asynchronous change** (AlpacaCore, issue #3922): StateChangeComplete read true right after SetAsync, while the change still ran.
- **An OnStep rotator move after derotation no longer reads as moving when it is at the target** (AlpacaCore, issue #3922): the poll stored the derotator state in the wrong field.
