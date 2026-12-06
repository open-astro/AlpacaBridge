### Changed

- **PrimaLuceLab request handling shared** (AlpacaCore, `primalucelab`): the framing, retries, two-key status gets, command answers and the port scan move from `primalucelab_protocol_wrapper.cpp` into a private `primalucelab_transport.{h,cpp}`, so another PrimaLuceLab device on its own port can share it. No behaviour change for the focuser or the ARCO; every message still names the device.
