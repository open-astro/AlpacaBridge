### Fixed

- **ZWO AM: an older stop check no longer replaces a newer one**, issue #2993 (follow-up to #2966). Two AbortSlews close together, or an AbortSlew and a GOTO, Park or FindHome bound stop, could start their stop checks in the wrong order. The older check then replaced the newer one and ended without a check, so a mount that did not stop never made Slewing raise "AbortSlew: the mount still reports motion after 3 stops". The checks now start in the order they were asked for.
