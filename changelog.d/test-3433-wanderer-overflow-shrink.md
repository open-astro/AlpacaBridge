### Changed (internal)

- **Tests: the Wanderer box overflow case streams 2000 bytes before the frame, not 20000**, issue #3433. The 20000-byte run could outlast the fake serial port's write budget on slow CI and drop the frame; 2000 bytes still overflows the read. The change was the last commit of #3434 and missed its merge.
