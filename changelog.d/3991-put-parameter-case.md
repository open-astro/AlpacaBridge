### Breaking changes

- **A Device API PUT parameter needs its exact name, upper and lower case included** (AlpacaHTTP, issue #3991): the server took the name of a PUT form parameter in any case. A name in another case now gets HTTP 400, as section 2.2.3 of the Alpaca API Reference and the ConformU protocol check require. `ClientID` or `ClientTransactionID` in another case is ignored, and the reply then has `ClientTransactionID` 0. This also applies to `ClientTransactionID` in a JSON body. GET parameters keep their names in any case, and the web UI and the management requests do not change. **After upgrading:** if a script of yours gets "Missing parameter", use the name from the Alpaca API definition, for example `Position=500` and not `position=500`.

### Fixed

- **The ConformU protocol check no longer reports "Bad casing" on PUT members** (AlpacaHTTP, issue #3991): see Breaking changes.
