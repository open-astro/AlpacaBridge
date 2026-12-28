### Fixed

- **Two changes of one device at the same time no longer lose it or bring it back** (AlpacaHTTP, issue #4021): `configuredevice`, `removedevice` and `updatedevice` for the same device now run one after the other. Before, a device removed while it was being added was there again after a restart, a removal could take out the new driver of an edit that was still stored, an edit that was refused could lose the old device when another request took its number, and a telescope's aperture or focal length set during an edit was lost at the next start. A change of another device does not wait.
- **A refused request gets its own ClientTransactionID back** (AlpacaHTTP, issue #4021): the 403 reply for a host name that is not allowed gave 0 for a normal form PUT. Both 403 replies now read the ID of a device request as every other reply does: from the body of a PUT under its exact name, from the query of a GET, else 0. Management requests keep any casing.

### Changed (docs)

- **The instructions state that a PUT parameter may come in the URL query** (AlpacaHTTP, issue #4021): this is a deliberate extension of the Alpaca protocol. The query name matches in any case and wins over the body. Nothing changes in the server.
