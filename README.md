# AlpacaBridge

<img src="docs/image/ab.png" alt="AlpacaBridge logo" width="420">

[![CI](https://github.com/open-astro/AlpacaBridge/actions/workflows/ci.yml/badge.svg)](https://github.com/open-astro/AlpacaBridge/actions/workflows/ci.yml)
[![Nightly Build](https://github.com/open-astro/AlpacaBridge/actions/workflows/nightly-build.yml/badge.svg)](https://github.com/open-astro/AlpacaBridge/actions/workflows/nightly-build.yml)
[![License: AGPL-3.0-or-later](https://img.shields.io/badge/License-AGPL--3.0--or--later-blue.svg)](LICENSE)
[![Platform](https://img.shields.io/badge/Platform-Debian%2013%20arm64-orange.svg)](#supported-hardware)
[![ConformU](https://img.shields.io/badge/ConformU-validated%20on%20hardware-success.svg)](SUPPORTED-DRIVERS.md)
[![PRs Welcome](https://img.shields.io/badge/PRs-welcome-brightgreen.svg)](docs/development.md)
[![Authored code](https://raw.githubusercontent.com/open-astro/AlpacaBridge/badges/authored-lines.svg)](docs/architecture.md#modules)

**The engine at the telescope.**

AlpacaBridge turns a single-board computer into a control server for your entire rig. Native ASCOM Alpaca drivers, running right at the telescope. No ASCOM Platform. No Windows box. No vendor drivers to chase down.

Flash it. Plug in your gear. Image from anywhere on your network with N.I.N.A., APT, CCDciel, Sequence Generator Pro, SharpCap, or [Ara](https://www.openastro.net).

#### [7.0.0] - 2026-12-28 &middot; [Changelog](CHANGELOG.md)

## Why AlpacaBridge

- **Proven, not promised.** Every driver is [validated with ASCOM ConformU](SUPPORTED-DRIVERS.md), on the actual hardware it supports.
- **123 validated devices. Twenty-three brands. One server.** Altair, Astroasis, Celestron, Deep Sky Dad, Gemini, iOptron, Canon and Nikon DSLRs, Jackery, OnStep, Open-Meteo, OpenWeather, Pegasus Astro, Player One Astronomy, PrimaLuceLab, QHY, Rainbow Astro, Sky-Watcher, SVBONY, ToupTek Astro, Unihedron SQM-LE (WeeWX plugin), WandererAstro, WeeWX, and ZWO.
- **Four brands are in the 7.0 beta only.** Deep Sky Dad, Jackery, OpenWeather and PrimaLuceLab come with 7.0.0; the stable 6.0.1 does not have them. Rainbow Astro, Pegasus Astro and Open-Meteo are newer still and come in the release after 7.0.0. The counts above include all of them. To try the beta, see [the beta channel](docs/beta-channel.md).
- **Plug in and go.** Vendor SDKs and udev rules come bundled. USB and Wi-Fi devices are auto-detected. No port hunting.
- **Manage it from a browser.** Configure every device from the built-in web UI, from any machine on your network.
- **Set it and forget it.** Installs from the OpenAstro APT repository, runs as a systemd service, starts on boot, updates from the web UI or APT.
- **Built with the manufacturers.** iOptron, Player One Astronomy, QHY, and ToupTek Astro supply hardware directly for driver development.

## Supported hardware

AlpacaBridge runs on **Debian 13 (Trixie)** `arm64`. The [OpenAstro docs](https://www.openastro.net/docs/sbc-install/overview) have a step-by-step guide for every supported machine.

### Unlock your device.

Give commercial astro gear a second life:

| Machine | | Setup guide |
|---------|---|-------------|
| iOptron iMate | Built hand-in-hand with iOptron, ready for OpenAstro | [iOptron iMate](https://www.openastro.net/docs/sbc-install/ioptron-imate) |
| ToupTek StellaVita (Pi CM4) | The same Pi CM4 inside, set free | [ToupTek StellaVita](https://www.openastro.net/docs/sbc-install/touptek-stellavita) |
| ZWO ASIAIR | The one that started it all; flash a fresh card and keep the original | [ZWO ASIAIR](https://www.openastro.net/docs/sbc-install/zwo-asiair) |
| ZWO ASIAIR Pro | Installs to a fresh card, leaves the stock card untouched | [ZWO ASIAIR Pro](https://www.openastro.net/docs/sbc-install/zwo-asiair-pro) |
| ZWO ASIAIR Plus (Pi CM4) | Back up the eMMC, then flash | [ZWO ASIAIR Plus (CM4)](https://www.openastro.net/docs/sbc-install/zwo-asiair-plus-cm4) |
| ZWO ASIAIR Plus (RK3568) | Backs up the stock software automatically | [ZWO ASIAIR Plus (RK3568)](https://www.openastro.net/docs/sbc-install/zwo-asiair-plus-rk3568) |

### Build your own.

Start from a bare board and pair it with the gear you choose:

| Machine | | Setup guide |
|---------|---|-------------|
| Orange Pi 4 Pro | The best value build; faster than a Pi 4 at a lower price, with a ready-made image | [Orange Pi 4 Pro](https://www.openastro.net/docs/sbc-install/orange-pi-4-pro) |
| Raspberry Pi 3B+ | The budget build; USB 2.0 only, so camera downloads take longer | [Raspberry Pi 3B+](https://www.openastro.net/docs/sbc-install/raspberry-pi-3) |
| Raspberry Pi 4 | The classic build; USB 3.0 speed on power any mount can supply | [Raspberry Pi 4](https://www.openastro.net/docs/sbc-install/raspberry-pi-4) |
| Raspberry Pi 5 | The fastest build; bring a 5V/5A supply to feed it | [Raspberry Pi 5](https://www.openastro.net/docs/sbc-install/raspberry-pi-5) |

Other Rockchip and Orange Pi arm64 boards running Debian 13 work with the standard Raspberry Pi instructions.

## Installation

Install AlpacaBridge from the [OpenAstro APT repository](https://apt.openastro.net) with these three steps.

AlpacaBridge is built for a single-purpose appliance: its udev rules let any member of the `plugdev` group open a supported USB device, and other software that uses the same cameras must run as a `plugdev` member. Do not install it on a shared machine. See [the LAN surface threat model](docs/decisions/0007-lan-surface-threat-model.md).

**1. Add the OpenAstro signing key**

```sh
sudo curl -fsSL https://apt.openastro.net/repo/openastro-archive-keyring.gpg \
    | sudo gpg --dearmor -o /usr/share/keyrings/openastro-archive-keyring.gpg
```

**2. Add the repository**

```sh
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/openastro-archive-keyring.gpg] \
https://apt.openastro.net trixie main" \
    | sudo tee /etc/apt/sources.list.d/openastro.list
```

**3. Install**

```sh
sudo apt update
sudo apt install alpacabridge
```

The service starts automatically and runs as the `alpacabridge` system user. Then open **http://localhost:6800/** (or your server's IP address, hostname or `<hostname>.local` from any machine on the network) and set up your devices. A name your router's DNS adds, such as `astropi.lan` or `astropi.fritz.box`, works too: the Host-name check (`http.host_check_enabled`) is off by default, and with it on such a name gets HTTP 403 until you add it to `http.allowed_hosts`; see [docs/troubleshooting.md](docs/troubleshooting.md#the-web-ui-or-api-answers-http-403-host--is-not-allowed).

<details>
<summary>Updating and uninstalling</summary>

```sh
sudo apt update && sudo apt install --only-upgrade alpacabridge   # update
sudo apt remove alpacabridge                                      # uninstall
```

Or from the web UI: **Updates** > **Check for updates**, then **Install update**. It updates AlpacaBridge and restarts the service. See [docs/software-update.md](docs/software-update.md).

</details>

## In the news

- ScopeTrader on the launch: [OpenAstro AlpacaBridge Launches and Why It Matters](https://scopetrader.com/openastro-alpacabridge-launches-and-why-it-matters/)
- ScopeTrader on the manufacturers rallying behind the project: [Open Astro Project Expands Alpaca Bridge Astronomy Hardware Support](https://scopetrader.com/open-astro-project-expands-alpaca-bridge-astronomy-hardware-support/)
- On video: [Installing AlpacaBridge on a ToupTek StellaVita](https://youtu.be/nVAS45OTltA)

## Learn more

- [OpenAstro docs](https://www.openastro.net/docs/intro): setup guides and the [FAQ](https://www.openastro.net/docs/faq)
- [SUPPORTED-DRIVERS.md](SUPPORTED-DRIVERS.md): the validated driver matrix
- [Development Guide](docs/development.md): building from source, writing drivers, running tests

## License

AlpacaBridge is licensed under the [GNU AGPL v3 or later](LICENSE). Derived versions stay open even when the bridge is embedded in a device and served over the network rather than shipped. An additional permission appended to the license (the vendor-SDK linking exception) allows combining AlpacaBridge with the proprietary device-vendor SDKs it needs to operate hardware.
