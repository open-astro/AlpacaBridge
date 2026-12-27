### Changed

- **OnStepX command reference refreshed to upstream `b5ec2dc8`** (OnStep), issue #3890. Upstream added a note after the `:SX9` weather setters: client-set values last 24 hours, sensor readings 30 minutes, and a setter cannot override a sensor. The driver sends none of these commands. The six new lines move every later line down, so the OnStep `ref:` citations after line 142 in `raw_command_policy.h` go up by 6; the Celestron NexStar citations cite another document and do not change.
