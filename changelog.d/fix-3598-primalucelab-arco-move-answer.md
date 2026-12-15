### Fixed
- **PrimaLuceLab ARCO: a move or Sync returns at once again instead of after 1 s** (AlpacaCore), issue #3598. The ARCO answers `MOVE_ABS {"DEG":d}` with `{"MOT2":{"DEG":"done"}}`, one level short of the request. The transport read that as a late answer to an earlier request, skipped it, waited out the whole 1000 ms reply timeout and reported the move as unanswered, so every MoveAbsolute, Move and Sync blocked for about 1.006 s and ConformU reported them as synchronous. A reply may now leave out a level the request has; a late answer to another command is still skipped.

### Added (tests)
- **PrimaLuceLab link: the ARCO's move answer without the MOVE_ABS level is accepted at once** (issue #3598). The fake PrimaLuceLab answers an ARCO move in the ARCO's own shape.
