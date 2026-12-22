# Third-party software: RPU operating system

The RPU (the Radxa CM5 controller board) runs a Debian 13 system built with the Armbian build framework. This lists the parts of that system that Menlo Research builds, changes or adds; every other package keeps its own notice where Debian puts it, in `/usr/share/doc/<package>/copyright` on the RPU. The firmware's own notices are in `/usr/share/doc/asimov-firmware/`.

The licence texts named below are in this directory. `third-party.json` holds the
same list for programs.

| Component | Version | Licence | Copyright | Source | Licence text |
|---|---|---|---|---|---|
| Linux kernel | 7.1.8 (Armbian edge, rockchip64) | GPL-2.0-only | Linus Torvalds and others | https://www.kernel.org | `/usr/share/doc/linux-image-edge-rockchip64/copyright` |
| U-Boot | Radxa fork, branch next-dev-v2024.10 | GPL-2.0-or-later | Wolfgang Denk and others | https://github.com/radxa/u-boot | `/usr/share/common-licenses/GPL-2` |
| Rockchip boot firmware | as built into U-Boot's `u-boot.itb` by Armbian | Rockchip binary licence (redistribution allowed, no source) | 2017-2023 Rockchip Electronics Co., Ltd. | https://github.com/rockchip-linux/rkbin | `rockchip-rkbin/LICENSE` |
| Device firmware files | armbian-firmware | Various redistributable firmware licences |  | https://github.com/armbian/firmware | `/lib/firmware/LICENSES` |
| RAUC | 1.15.2 | LGPL-2.1-or-later |  | https://rauc.io | `/usr/share/doc/rauc/copyright` |
| libnl | 3.12 | LGPL-2.1-only |  | https://github.com/thom311/libnl | `/usr/share/doc/libnl-3-200/copyright` |
| Debian packages | Debian 13 (trixie), built by Armbian | Various; each package states its own |  | https://www.debian.org | `/usr/share/doc` |

## Changes made by Menlo Research

- **Linux kernel**: built with a real-time (PREEMPT_RT) configuration and three patches (`can-mcp251xfd-tef-no-new-object`, `remove-pmic-sleep-4-binding`, `rk3588s-radxa-cm5-io-can-spi-pio`), with three device-tree overlays added (`mcb-io`, `asimov-reset`, `asimov-pmic-reset`).
- **U-Boot**: one patch (`asimov-persistent-env-defines`), so that the boot environment the A/B update uses is kept on the eMMC.

## Remarks

- **Rockchip boot firmware**: The memory-initialisation code and the ARM Trusted Firmware (BL31) image for the RK3588S, shipped by Rockchip as binaries.
- **Device firmware files**: Binary firmware for peripheral chips, under `/lib/firmware`. Each vendor's licence is in the directory named here.
- **RAUC**: The A/B update client, unmodified, from Debian.
- **libnl**: Used by RAUC, unmodified, from Debian.
- **Debian packages**: About 290 unmodified packages. Each one's licence and copyright notice is in `/usr/share/doc/<package>/copyright`; the full texts of the common licences are in `/usr/share/common-licenses/`.

## Licence exceptions

- **Linux kernel**: The operating system kernel, a separate program from the robot's own software. Its source, with the changes, is offered under Source code below.
- **U-Boot**: The boot loader, a separate program from the robot's own software. Its source, with the change, is offered under Source code below.

## Source code

Menlo Research provides the complete source code of the GPL and LGPL programs in this software, such as the Linux kernel, to anyone, free of charge, as a download, for at least three years after this version was last shipped. To get it, write to the contact below and name the software version.

This covers:

- the Linux kernel, with its configuration, the three patches and the device-tree overlays
- U-Boot, with its patch
- the GPL and LGPL packages of the Debian system, including RAUC and libnl

Contact: opensource@menlo.ai
