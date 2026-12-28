### Fixed
- **WandererAstro cover, filter wheel and box: a reconnect finds its device after two USB units swap ports** (AlpacaCore, issue #3605): an auto-detected driver remembers its port and tries it first. When that port streamed another WandererAstro product, the connect read it as silence, and every later connect failed the same way until the driver was created again. The connect now recognises the other product's model name and scans again, as the rotator already did. With a fixed port, the error names the product that answered. Silence and unknown bytes still do not start a scan.

### Added (tests)
- **WandererAstro port swap cases** (issue #3605): the cover, wheel and box each hear every other product on their port, silence and unknown bytes, and reconnect after a swap.
