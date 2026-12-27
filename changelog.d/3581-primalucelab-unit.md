### Changed (internal)

- **PrimaLuceLab ALTO and GIOTTO: one unit link and one driver holder** (AlpacaCore, issue #3581): the connect handshake, the identity reads, the link health, the state poll, the link-loss stamp and the by-index resolve that the two drivers each carried are now one private `UnitLink` and `UnitHolder` (`primalucelab_unit.{h,cpp}`), held as members. Each driver keeps its own commands, states, teardown and lock order. No change in what a client sees; the GIOTTO's brightness range is now logged on its own line at connect.

### Changed (tests)

- **PrimaLuceLab ALTO and GIOTTO: one fake core, shared cases run on both** (AlpacaCore, issue #3581): the two fakes share their pseudo-terminal reader and fault knobs (`fake_primalucelab_unit.h`), and the 16 cases that were written twice run from one `test_primalucelab_units.cpp` over both devices.
