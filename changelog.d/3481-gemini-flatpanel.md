### Fixed

- **Serial devices with no status poll: a pulled USB cable reads `Connected` false at once** (AlpacaCore, issue #3481). The Gemini flat panels, QHY CFW3, WandererRotator, iOptron iEFW, iEAF and iFR, and the PrimaLuceLab focuser and rotator only talk to the device when a client sends a command, so an idle pull failed nothing: on the 7.0 rig a Gemini Motorized Flat Panel V3 kept `Connected` true for 15 s after its cable was pulled, until a `CoverState` read met the dead port. The serial link now remembers which device node it opened and checks, with no I/O, whether that node is still there whenever `Connected` or any member is read. A pulled adapter is then a lost link straight away: `Connected` false, members `NotConnected`, `DeviceState` empty, the port released and the reason "Serial link lost (device node gone)" in the device list until the next Connect, which reopens it with no Disconnect first.

### Added (tests)

- **Serial link: a removed device node is a lost link with no I/O, a path that now names another device is one too, a closed link never becomes lost, and a moved link keeps watching its node; each request/response serial driver reads `Connected` false after an idle pull before any command and a Connect after the replug reopens it** (issue #3481).
