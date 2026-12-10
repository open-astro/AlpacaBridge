### Changed

- **Celestron CGX: the SkyPortal WiFi host can be a host name** (AlpacaCore, #2969): the CGX device entry now accepts a host name such as `cgx.local` for the SkyPortal WiFi adapter, as well as an IPv4 or IPv6 address. The driver looks the name up inside the connect timeout since #2712. A host with a NUL character is still refused.
