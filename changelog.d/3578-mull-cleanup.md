### Fixed (tooling)
- **Weekly Mull reports exclude implicit destructor calls** (CI, issue #3578). The compiler filter keeps real void calls eligible for mutation when a temporary shares their source location.
