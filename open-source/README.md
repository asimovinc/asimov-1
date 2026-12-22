# Open-source software source code

The Asimov robot software includes programs licensed under the GNU GPL and LGPL. This directory publishes their complete corresponding source code, including the changes Menlo made to the Linux kernel and U-Boot boot loader of the robot's controller board (RPU).

## Asimov robot software 0.2.4.dev.202612150217.94d475b

| | |
|---|---|
| Download | [asimov-gpl-source-0.2.4.dev.202612150217.94d475b.tar.xz](https://github.com/asimovinc/asimov-1/releases/download/gpl-source-2026-12-15/asimov-gpl-source-0.2.4.dev.202612150217.94d475b.tar.xz) (249 MiB) |
| SHA256 | `b25bf46118b2541e169589e9ddfec36c28a0f65edb38e2411d3e905c7dcb7fc8` |

The archive contains:

- the RPU's Linux kernel 7.1.8 and U-Boot as compiled: the upstream source, every patch in the order it was applied, the configuration and Menlo's device-tree overlays, with a script that rebuilds each source tree exactly as it was compiled;
- the build framework and the build configuration that controlled the compilation;
- the list of packages installed on each of the robot's computers, with version and licence, and the source of RAUC and libnl;
- the third-party notices shipped on the robot, and the licence texts.

Its `README.md` describes each part and how to rebuild it.

The folder [`0.2.4.dev.202612150217.94d475b/`](0.2.4.dev.202612150217.94d475b/) holds the archive's smaller files, so Menlo's changes can be read without downloading it: the README, Menlo's kernel and U-Boot patches, the kernel configuration, the device-tree overlays, the rebuild recipes, the package lists and the notices. The upstream source archives are only in the download.
