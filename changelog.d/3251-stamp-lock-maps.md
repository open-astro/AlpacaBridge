### Changed

- **OnStep and iOptron lock maps name the loss-stamp locks** (docs, issue #3251): the vendor instructions now say which lock orders each loss stamp added in #3276 (`stamp_mutex_` in the OnStep focuser, rotator and switch and the iFR session holder, `mutex_` in the iEFW guard, `firmware_mutex_` in the iEAF guard) and that a `Connected` read never stamps. The code comments no longer call `stamp_mutex_` a leaf, since the stamp's own mutex is taken under it. No behaviour change.
