### Fixed

- OnStep telescope sends both directional stops on the requested axis for `MoveAxis(axis, 0)` and reports `InvalidWhileParked` when the mount is parked, as required by ITelescopeV4 (#2078).
