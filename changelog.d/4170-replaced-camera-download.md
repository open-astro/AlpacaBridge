### Fixed
- **Editing a Remote Alpaca camera ends its old image download** (AlpacaHTTP, issue #4170). A stalled download could block images from every camera and delay server shutdown for up to five minutes. A rejected edit leaves the download running.
