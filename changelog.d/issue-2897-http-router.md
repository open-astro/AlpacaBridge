### Removed
- **The unused ManagementDriver hook** (AlpacaCore and AlpacaHTTP, issue #2897): `Server::set_management_driver`, `Router::set_management_driver`, the router branches that read it and `alpacacore/managementdriver.h` are gone. Nothing set or implemented it: the Router has answered the management description from its own server settings all along.

### Added (tests)
- **AlpacaHTTP router** (issue #2897) has a router-focused test binary for the management handlers (log level, description, configure, remove and update device, log files, attached devices, WiFi over the fake NetworkManager bus, software update), the common device members (Connected, Connect, SupportedActions, Action, Command*), static web files and setup pages, and the error envelope of each handler. Unreachable checks are gone, and functions whose only missed line was the exception cleanup of a returned local now take it by value.
