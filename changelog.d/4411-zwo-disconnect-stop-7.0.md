### Fixed
- **ZWO AM mounts: a Disconnect during a MoveAxis always sends its stop** (AlpacaCore, issue #4411): the status poll could close the link just after the Disconnect began and before the stop was sent. The axis then moved on until the next Connect. The poll now closes the link only when the link is lost. Tested with the fake mount only.
