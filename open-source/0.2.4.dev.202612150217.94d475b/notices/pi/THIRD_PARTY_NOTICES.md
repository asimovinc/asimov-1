# Third-party software: Robot computer operating system

The robot computer (the Raspberry Pi 5) runs Raspberry Pi OS, which is Debian 13. This lists what Menlo Research adds to that system outside the robot software itself; every other package keeps its own notice where Debian puts it, in `/usr/share/doc/<package>/copyright`. The notices of the robot software (Edge, the Manager and their Python runtime) are in `/opt/asimov/current/third-party/`, and those of the system services in `/usr/share/doc/asimov-system/`.

The licence texts named below are in this directory. `third-party.json` holds the
same list for programs.

| Component | Version | Licence | Copyright | Source | Licence text |
|---|---|---|---|---|---|
| LiveKit server | 1.13.3 | Apache-2.0 | LiveKit, Inc. | https://github.com/livekit/livekit | `livekit-server/LICENSE` |
| Mender client | mender-update and mender-auth, from Northern.tech's package repository | Apache-2.0 | Northern.tech AS | https://mender.io | `/usr/share/doc/mender-update/copyright` |
| Linux kernel | as Raspberry Pi OS ships it (linux-image-rpi-2712) | GPL-2.0-only | Linus Torvalds and others | https://github.com/raspberrypi/linux | `/usr/share/doc/linux-image-rpi-2712/copyright` |
| Raspberry Pi firmware | raspi-firmware, rpi-eeprom | Broadcom and Raspberry Pi binary licences (redistribution allowed, no source) | Broadcom Corporation, Raspberry Pi Ltd | https://github.com/raspberrypi/firmware | `/usr/share/doc/raspi-firmware/copyright` |
| Debian and Raspberry Pi OS packages | Debian 13 (trixie) | Various; each package states its own |  | https://www.raspberrypi.com/software/ | `/usr/share/doc` |

## Remarks

- **LiveKit server**: The video and audio server, `/usr/local/bin/livekit-server`: LiveKit's release binary, unmodified. It is one program built from LiveKit's source and the Go modules that source names; the release carries the one licence text shipped here.
- **Mender client**: The update client, unmodified.
- **Linux kernel**: Unmodified.
- **Raspberry Pi firmware**: The boot firmware of the Raspberry Pi, unmodified.
- **Debian and Raspberry Pi OS packages**: About 700 unmodified packages. Each one's licence and copyright notice is in `/usr/share/doc/<package>/copyright`; the full texts of the common licences are in `/usr/share/common-licenses/`.

## Licence exceptions

- **Linux kernel**: The operating system kernel, a separate program from the robot's own software. Its source is offered under Source code below.

## Source code

Menlo Research provides the complete source code of the GPL and LGPL programs in this software, such as the Linux kernel, to anyone, free of charge, as a download, for at least three years after this version was last shipped. To get it, write to the contact below and name the software version.

This covers:

- the Linux kernel as Raspberry Pi OS ships it
- the GPL and LGPL packages of the Debian system
- libgpiod, built into the `gpiod` Python package that Edge uses (LGPL-2.1-or-later)

Contact: opensource@menlo.ai
