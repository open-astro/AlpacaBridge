### Fixed

- **PrimaLuceLab GIOTTO fade reporting after a lost reply** (AlpacaCore, vendor `primalucelab`): the driver decided at the first status poll whether the panel reports `LIGHT_STATUS`. A first `LIGHT_STATUS` get with no reply (a lost line) made it decide "not reported" until the next Connect, so `CalibratorOn` was `Ready` at once during every fade. Now only an answer decides it: a refusal, a reply without the key, or a value that is not text. A get with no reply is no fade for that poll, and the next poll asks again. The shared PrimaLuceLab transport throws `NoReply` (a `DriverException`) for an exchange that gets no reply, so a caller can tell silence from an answer.
- **PrimaLuceLab GIOTTO state write after a Disconnect** (AlpacaCore, vendor `primalucelab`): a `CalibratorOn` or `CalibratorOff` that was on the wire when a Disconnect came could write its result into the frame that the Disconnect had just reset. A Disconnect now turns `Connected` false under the command lock, and a command commits nothing after it.

### Added (tests)

- **PrimaLuceLab GIOTTO case** (AlpacaCore): "an unanswered first LIGHT_STATUS is asked again, not taken as not reported".
