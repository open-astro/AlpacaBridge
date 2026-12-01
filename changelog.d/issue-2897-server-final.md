### Added (tests)
- **HTTP restart before a stopped thread reap** (AlpacaHTTP, issue #2897). Exercise an HTTP server restart immediately before a stopped server reaps its thread, and share typed response timeout defaults across normal and error replies.
