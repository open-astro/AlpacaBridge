### Fixed (docs)
- **User docs match the code** (docs, issue #3919). The corrections that matter most at the telescope:
  - **Celestron hand controller**: `SiteLatitude`, `SiteLongitude` and `UTCDate` writes reach an aligned mount, and a clock change shifts its pointing model. Set them before the alignment.
  - **Power ports**: the Verify steps no longer use `gpioget`, which can cut the power after a disconnect. The boot state of the ports is given for each board.
  - **MoveAxis**: the mount stops after 10 s without a client request, not 30 s.
  - **Wi-Fi API**: an omitted field of a `PUT` on `profiles` or `ap` resets the saved value.
  - **Beta channel**: the `update_packages_url` step is gone. It was not needed and it disabled the channel selector.
