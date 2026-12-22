# Asimov robot software 0.2.4.dev.202612150217.94d475b: GPL and LGPL source code

This is the source code that Menlo Research offers, in the written offer that comes with every
Asimov robot, for the GPL and LGPL programs in Asimov robot software version **0.2.4.dev.202612150217.94d475b**
(source revision `94d475b1167a9320a32993a547e4c20caf902c28`). It contains, in full, the source of the programs Menlo
compiles or changes, and lists the unmodified GPL and LGPL packages of both of the robot's
computers with their exact versions.

The robot has two computers. The **RPU** (the Radxa CM5 controller board) runs a Debian 13
system built with the Armbian build framework, with a Linux kernel and U-Boot that Menlo
configures and patches. The **robot computer** (a Raspberry Pi 5) runs Raspberry Pi OS, with
its kernel and packages unmodified.

## Contents

| Path | What |
|---|---|
| `kernel/` | the RPU's Linux kernel 7.1.8 as compiled: the upstream source, every patch in the order it was applied, the configuration, Menlo's device-tree overlays |
| `u-boot/` | the RPU's U-Boot as compiled: the upstream source at the exact commit, every patch in order |
| `build/` | the scripts that controlled the compilation: the Armbian build framework at the exact commit, and Menlo's build configuration for the kernel and U-Boot |
| `unmodified/` | the packages installed on each computer, with version, source package and licence; the source of RAUC and libnl as the RPU ships them; the source of the GPL and LGPL Python packages of the robot application |
| `notices/` | the third-party notices of each computer, with the written offer, as they are on the robot (`rpu/`, `pi/`) |
| `LICENSES/` | the texts of the GNU GPL 2.0 and 3.0 and the GNU LGPL 2.1 and 3.0 |
| `SHA256SUMS` | the SHA256 of every file here |

## The RPU's Linux kernel

- Upstream: Linux 7.1.8, `kernel/linux-7.1.8.tar.xz` from kernel.org (git commit
  `25c76bea853d0db65b51fb4697a47cbfd9e35e76`, the tag `v7.1.8` of the stable tree).
- Built by the Armbian build framework (`build/armbian-build-3fb3329393a15ff496eb92e90d198bc45b6bbeba.tar.gz`, commit `3fb3329393a15ff496eb92e90d198bc45b6bbeba`)
  for `BOARD=radxa-cm5-io BRANCH=edge`, which compiles the kernel as `7.1.8-edge-rockchip64`.
- Patches, in `kernel/patches/`, applied in the order of `kernel/recipe`:
  - `generated/armbian-drivers.patch`: the out-of-tree Wi-Fi and Bluetooth drivers the
    framework adds to every kernel it builds (its "drivers harness",
    `lib/functions/compilation/patch/drivers_network.sh`). The framework makes this patch at
    build time from other repositories pinned to commits; it is included as it was made.
  - `armbian/`: the framework's 171 patch files for this kernel family
    (`patch/kernel/archive/rockchip64-7.1` in the framework), and 183 files it adds
    bare (`armbian/dt/`, `armbian/overlay/`). A patch file holding several patches is applied
    one patch at a time, as the framework does, from `split/`.
  - `menlo/`: Menlo's 3 patch files, each with a description of the change.
  - `generated/armbian-dt-makefile.patch`: the framework's last step, which lists the device
    trees it added in the device-tree Makefile.
- `kernel/config`: the configuration the kernel was compiled with (`/boot/config-7.1.8-edge-rockchip64`
  on the RPU). It comes from Menlo's `kernel/linux-rockchip64-edge.config` (a real-time,
  PREEMPT_RT, configuration), which the framework completes with `make olddefconfig` and its
  own settings (`lib/functions/compilation/kernel-config.sh` and `armbian-kernel.sh`).
- `kernel/overlays/`: Menlo's device-tree overlays. They are not part of the kernel tree: the
  image build compiles each one into `/boot/overlay-user/<name>.dtbo` with
  `dtc -@ -I dts -O dtb -o <name>.dtbo <name>.dts`, and U-Boot applies them at boot.

To get the source tree exactly as it was compiled:

    cd kernel && ./prepare-source.sh ../linux-7.1.8-asimov

`prepare-source.sh` extracts the upstream archive, applies each patch with GNU patch as the
framework does, adds the bare files, and checks that the result has the git tree id
`112688876fe780a6db4228470da80a415abc0bf9`, the tree that was compiled. To compile it on its own, outside the
framework (with an aarch64 cross-compiler, for example Debian's `gcc-aarch64-linux-gnu`):

    cd ../linux-7.1.8-asimov
    cp ../kernel/config .config
    make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- olddefconfig
    make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- LOCALVERSION=-edge-rockchip64 -j"$(nproc)" Image modules dtbs

## The RPU's U-Boot

- Upstream: Radxa's U-Boot for Rockchip SoCs (`https://github.com/radxa/u-boot`) at commit
  `39cd993e5d6296635438e84f4576b3a9bf76f86e` (its version string is 2017.09), `u-boot/u-boot-39cd993e5d6296635438e84f4576b3a9bf76f86e.tar.gz`.
- Patches, in `u-boot/patches/`, applied in the order of `u-boot/recipe`: the framework's
  3 patch files for this tree (`patch/u-boot/legacy/u-boot-radxa-rk35xx`), with the
  63 files (board configurations and device trees) it adds bare, and Menlo's
  1 patch file in `menlo/`, which keeps the boot environment in the eMMC.
- Configuration: `radxa-cm5-io-rk3588s_defconfig`, changed by Menlo's build hook
  `post_config_uboot_target__asimov_persistent_env` in
  `build/images/rpu/userpatches/config/boards/radxa-cm5-io.conf`: the environment is kept in the
  eMMC at offset 0x3f8000 (0x8000 bytes), with `CONFIG_CMD_SETEXPR` and `CONFIG_CMD_SAVEENV`.

To get the source tree exactly as it was compiled:

    cd u-boot && ./prepare-source.sh ../u-boot-asimov

which checks the result against the git tree id `7c8d6ddba1e8e2f841a694e370b9268c9a7ec366`. The framework compiles it
for `radxa-cm5-io-rk3588s_defconfig` with Rockchip's DDR initialisation and BL31 binaries from Rockchip's
`rkbin` repository; those are not GPL software and are not included.

## Rebuilding with the build framework

The kernel and U-Boot were built by the Armbian build framework at commit `3fb3329393a15ff496eb92e90d198bc45b6bbeba`
(`build/armbian-build-3fb3329393a15ff496eb92e90d198bc45b6bbeba.tar.gz`) with these parameters: `BOARD=radxa-cm5-io`, `BRANCH=edge`,
`RELEASE=trixie`, `KERNEL_CONFIGURE=no`, `EXPERT=yes`. Menlo's
`userpatches/` (in `build/images/rpu/userpatches/`: the board configuration, which pins the
kernel version and holds the U-Boot hook, the kernel configuration, the patches and the
overlays) were copied into the framework's `userpatches/`. To build the same kernel and U-Boot
packages (the framework runs in Docker):

    mkdir armbian && tar -xzf build/armbian-build-3fb3329393a15ff496eb92e90d198bc45b6bbeba.tar.gz -C armbian --strip-components=1
    cp -R build/images/rpu/userpatches armbian/userpatches
    cd armbian
    ./compile.sh kernel BOARD=radxa-cm5-io BRANCH=edge RELEASE=trixie KERNEL_CONFIGURE=no EXPERT=yes
    ./compile.sh uboot  BOARD=radxa-cm5-io BRANCH=edge RELEASE=trixie EXPERT=yes

The build of the full robot image is not part of this release.

## Unmodified programs

The other GPL and LGPL programs on the robot are used as their distributions ship them, without
change.

- RPU: 292 Debian 13 packages, 253 of them with a GPL or LGPL licence in their
  copyright file. `unmodified/packages-rpu.tsv`. Among them are RAUC, the RPU's update client,
  and libnl, the library it uses, which the image build installs from Debian; their Debian
  source packages, at the versions shipped, are included: rauc 1.15.2-1 in `unmodified/rauc/`; libnl3 3.12.0-2 in `unmodified/libnl/`.
- Robot computer: 702 Raspberry Pi OS and Debian packages, 515 of them with a
  GPL or LGPL licence; the kernel is Raspberry Pi OS's own (linux-image-6.18.65+rpt-rpi-2712 1:6.18.65-1+rpt1; linux-image-6.18.65+rpt-rpi-v8 1:6.18.65-1+rpt1; linux-image-rpi-2712 1:6.18.65-1+rpt1; linux-image-rpi-v8 1:6.18.65-1+rpt1).
  `unmodified/packages-pi.tsv`.
- The robot application's Python environments contain these GPL or LGPL Python packages,
  unmodified: gpiod 2.5.0 (LGPL-2.1-or-later). Their source distributions, at the versions installed, are in
  `unmodified/python/` (listed in `unmodified/python-packages.tsv`).

Each list gives, per installed package: name, version, architecture, source package and source
version, whether its copyright file names the GPL or LGPL, and the licences its copyright file
declares. The source packages of the GPL and LGPL entries, at exactly those versions, are
326 Debian and Raspberry Pi OS source packages, 1510 MB in all.
`unmodified/sources.tsv` names each one, its files, and the archive that holds it (Debian,
snapshot.debian.org, archive.raspberrypi.com; "armbian" for the packages the Armbian framework
builds, whose source is the framework in `build/`). Apart from RAUC and libnl above,
they are not in this archive; Menlo provides them on request.

## Licences

The Linux kernel is under the GNU GPL version 2 only (with the syscall note), U-Boot under the
GNU GPL version 2 or later; the files of each tree state their own licence. The Armbian build
framework is under the GNU GPL version 2. Menlo's kernel and U-Boot patches, kernel
configuration and device-tree overlays are provided under the licence of the program they
change: the GNU GPL version 2 for the kernel, the GNU GPL version 2 or later for U-Boot. The
licence texts are in `LICENSES/`.

## How this release was checked

- Image `asimov-rpu-0.2.4.dev.202612150217.94d475b.img.xz`: SHA256 `732be4cb40265c5189dc39f8e834dcd6e12d38c03195ab50cdcf76120b870bcf`.
- The RPU image identifies itself (`/etc/asimov-rpu-version`) as version 0.2.4.dev.202612150217.94d475b, built from source revision `94d475b1167a9320a32993a547e4c20caf902c28`.
- The kernel patches, configuration and driver patch match the hashes recorded in the image's kernel package (patches `e2a35488fdc88d77`, configuration `8823c35544bb7b82`, drivers `398d1f81_253338bb`).
- The U-Boot patches match the hash recorded in the image's U-Boot package (`75d1d589e0f06b39`).
- `linux-7.1.8.tar.xz` has the SHA256 that kernel.org publishes for it (`ff01dcb449279d5b4cfccdb01fee639cf5ff1803f1749a77844dd33915422c49`).
- The content of `linux-7.1.8.tar.xz` is the git tree `c4de8d0116a03debd19b213c8e80fa5f418138e0` of the upstream commit `25c76bea853d0db65b51fb4697a47cbfd9e35e76`.
- The kernel tree that `kernel/prepare-source.sh` rebuilds (git tree `112688876fe780a6db4228470da80a415abc0bf9`) is identical to the tree the Armbian build framework's own patcher makes from the same inputs.
- The content of `u-boot-39cd993e5d6296635438e84f4576b3a9bf76f86e.tar.gz` is the git tree `6bd2da710efd8f654f251a44b16b3ad6b63e389c` of the upstream commit `39cd993e5d6296635438e84f4576b3a9bf76f86e`.
- The U-Boot tree that `u-boot/prepare-source.sh` rebuilds (git tree `7c8d6ddba1e8e2f841a694e370b9268c9a7ec366`) is identical to the tree the Armbian build framework's own patcher makes from the same inputs.
- Image `asimov-rpi-0.2.4.dev.202612150217.94d475b.img.xz`: SHA256 `2c7ccae5ff44ffbeb49901fd39ab0d80f7de07eef32f3a4bac12caa5206737cf`.
- The robot computer image was built from the same source revision.
- The source of rauc 1.15.2-1 in `unmodified/rauc/` is complete: every file matches the SHA256 its `.dsc` lists.
- The source of libnl3 3.12.0-2 in `unmodified/libnl/` is complete: every file matches the SHA256 its `.dsc` lists.
- `gpiod-2.5.0.tar.gz` (SHA256 `53ae5a1f14d6388c155b591ca0fc0cfa73b44d4f6d8d117e8a9e68f5902d187a`) is the source distribution of the version the robot application installs.
- Every file of this archive is listed with its SHA256 in `SHA256SUMS`, and both
  `prepare-source.sh` scripts check the tree they rebuild against its git tree id.
