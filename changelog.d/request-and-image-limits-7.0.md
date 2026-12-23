### Breaking changes

- **Cameras that do not use PTP are no longer detected** (GPhoto camera): this is about Pentax DSLRs that use the Pentax protocol (such as the K-1, K-3 III and K-70), old cameras such as the Canon EOS D30 and D60, early Canon PowerShot and Nikon CoolPix models, and toy cameras, and about a Canon EOS 10D, 20D, 300D, 350D or 5D that is not set to PTP. Every tested Canon and Nikon body still works, and so does every other camera that uses PTP. **After upgrading:** if you had such a camera connected together with a supported one, check the camera index of the supported one, because the list is shorter.

### Fixed

- **The server keeps answering when other clients are slow or misbehave** (AlpacaHTTP): a connection now takes a worker only once its whole request has arrived, so clients that never finish a request no longer block NINA, PHD2 or the web UI. The body of a request has 30 s to arrive after its headers. One address uses at most half of `http.thread_pool_size` at the same time, and its other requests wait for their turn. One IPv6 /64 network may hold four times `http.max_connections_per_ip` connections.
- **Camera images use less memory when several clients download them** (camera, AlpacaHTTP): clients that ask for the same frame share one copy until it is sent. The images that wait to be sent take at most a quarter of the memory of the board, between 256 MiB and 1 GiB. Past that an image request waits up to 30 s and then asks the client to try again.
- **Editing a device no longer loses it when the new settings are refused** (web UI, AlpacaHTTP): the web UI removed the saved device before it sent the new settings. The server now replaces the device in one step and keeps the old one, still connected, when it refuses the new settings.
- **The server recovers when it runs out of file descriptors** (AlpacaHTTP): it used a full CPU core and filled the log while it waited. It now waits between tries and logs once a minute.
- **One computer can no longer use up all client places of a device** (AlpacaHTTP): one address can hold at most 48 of the 256 `Connected` places, so other clients can still connect.
- **Wi-Fi scans no longer block the server** (Wi-Fi, web UI): several scans at the same time could keep every other client waiting. One scan now runs at a time, and a request that comes during it gets the list of the last scan at once. The other Wi-Fi settings stay usable during a scan.
- **A failed update check no longer writes warnings to the log** (software update): the web UI still shows why the check failed. The log has the reason at INFO.

### Security

- **The password in a WeeWX address is hidden from clients** (WeeWX, web UI): `configureddevices` showed the saved `weewxUrl` with its password. It now shows `********`. Saving the device again keeps the password as long as the address has the same server and user; for another one the web UI asks for the password again.
- **The WeeWX address must be an `http` or `https` one** (WeeWX): the server refuses any other kind, or more than 8192 characters, when you save the device. Such an address never worked.
- **A request with deeply nested JSON is refused** (AlpacaHTTP): such a request could use most of the memory a server thread has for its calls. The limit is 64 levels.
- **Installing the package writes its state file as the service user** (Debian package): a link in that directory can no longer make the installer change another file.
- **Error texts from another Alpaca server are cut to 1 KiB** (Remote Alpaca): a faulty server could send an error text as large as an image, which went to the client and the log.
- **The package no longer contains camera drivers that it does not need** (GPhoto camera): the bundled libgphoto2 had drivers for many cameras that AlpacaBridge does not support, and two of them had known security defects (CVE-2026-120451 and CVE-2026-138158) that a USB device could use. Only the PTP driver for Canon, Nikon and Sony cameras is left; for the cameras that drop out, see Breaking changes.
