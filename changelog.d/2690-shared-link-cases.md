### Changed

- **The WandererAstro cover, filter wheel and box share one set of link test cases**, issue #2690 (last Fix item). The ten link cases each driver's test file carried (the #1202 port ownership four, the #1988 cable pulled, command on a pulled cable, 30 s silence, loss reason, Connect over a lost link, and EBADF) are now template cases in `test_wandererastro_stream_link.cpp`, run over a small traits struct per device. No production code changes. Fake evidence only.
