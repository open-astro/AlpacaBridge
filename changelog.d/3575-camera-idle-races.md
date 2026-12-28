### Fixed (tests)
- **QHY camera mode-transaction case waits for the exposure to end** (issue #3576): the case took the in-SDK flag as the end of the first exposure, but the flag clears while the capture session is still busy, so the competing reconnect could cancel that exposure and fail the case. It now waits for the exposure's thread to exit.
