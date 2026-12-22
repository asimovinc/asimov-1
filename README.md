# Asimov 1: Open-Source Humanoid Robot

[![License: CERN-OHL-S-2.0](https://img.shields.io/badge/Hardware-CERN--OHL--S--2.0-blue)](HARDWARE-LICENSE.txt)
[![License: Software](https://img.shields.io/badge/Software-GPL--2.0-blue)](SOFTWARE-LICENSE.txt)

Asimov is an open-source humanoid robot that you can build, train and customize.

![Asimov v1](assets/asimov-v1.jpg)
<p align="center">
  <a href="https://asimov.inc">Website</a> ·
  <a href="https://manual.asimov.inc">Manual</a> ·
  <a href="https://asimov.inc/diy-kit">DIY Kit</a> ·
  <a href="https://static.asimov.inc/asimov/v1/asimov-v1-20260924.html">3D Model</a> ·
  <a href="mechanical/accessories/README.md">Accessories</a> ·
  <a href="https://discord.gg/HzDfGN7kUw">Discord</a> ·
  <a href="https://x.com/asimovinc">X</a> ·
  <a href="https://forum.menlo.ai">Forum</a>
</p>

Asimov 1 is a 1.2 m, 35 kg biped with 25 actuated degrees of freedom. This repository contains the mechanical CAD, electrical CAD, simulation model, and onboard software to build, simulate, and customize Asimov 1.

---

## Specifications

| Spec | Value |
|---|---|
| Height | 1.2 m |
| Weight | 35 kg |
| Degrees of Freedom | 25 actuated |
| Legs | 6 DOF x 2 |
| Arms | 5 DOF x 2 (shoulder pitch/roll/yaw, elbow, wrist yaw) |
| Torso | 1 DOF waist yaw, 10 W 4 ohm speaker, 6 DOF IMU |
| Head | 2 DOF neck (neck yaw, neck pitch), stereo microphone array, 2MP monocular camera |
| CAN Bus | 5 @ 1Mbps + 1 @ 500kbps |
| Onboard Compute | Raspberry Pi 5 (media + network) + Radxa CM5 (motion control) |
| Structural Materials | 7075 aluminium, MJF PA12 nylon |

| Activity | Rated Load | Peak Load |
|---|---|---|
| Squat | 5 kg | - |
| Bicep curl | 5 kg each arm | 15 kg each arm |
| Front raise | 5 kg each arm | 15 kg each arm |
| Lateral raise | 6 kg each arm | 18 kg each arm |

---

## Build your own Asimov

> [!TIP]
> **Option 1: DIY Kit:** Everything you need to build Asimov 1, unassembled. Shipping now for $20,000. [Order now →](https://menlo.ai/asimov-1#buy)

> [!NOTE]
> **Option 2: Self-source:** Pull the [BOM](https://docs.asimov.inc/asimov/1/overview#bill-of-materials) and fabricate everything yourself. [Assembly Manual →](https://docs.menlo.ai/asimov/1)

### DIY Kit

| Category | Included | Not Included |
|---|---|---|
| Hardware | All BOM components (unassembled), power supply & cabling, spare parts | Tools, hands ([print the Asimov 1 Display Hands](mechanical/accessories/display_hands/README.md)) |
| Compute | RPi edge board, motion control board, network board, power distribution board | 4G/5G modules |
| Sensors | Monocular camera, IMUs, mic, speaker, motor joint states | Lidar, 360 cam |
| Docs | Quick start guide, manual, DIY build videos | — |

**[Pre-order the Asimov 1 DIY Kit →](https://asimov.inc/diy-kit)**

### Self-source

Start with the repo-local [fabrication manifest](mechanical/FABRICATION_MANIFEST.csv) for the CAD-derived part inventory, then cross-reference the [BOM](https://docs.asimov.inc/asimov/1/overview#bill-of-materials) and assembly manual for procurement details, sourcing, and fabrication notes.

See the [mechanical fabrication guide](mechanical/README.md) for the part-naming chart and material/process classes. The accessories have their own section [below](#accessories).

**[Assembly Manual →](https://manual.asimov.inc)**

---

## Accessories

Parts we use on our own robots, free to print and build. The DIY kit doesn't include them.

| [Asimov 1 Display Hands](mechanical/accessories/display_hands/README.md) | [Asimov 1 Shoes](mechanical/accessories/shoes/README.md) | [Asimov 1 Chair](mechanical/accessories/chair/README.md) |
|---|---|---|
| [![Asimov 1 Display Hand on the wrist](mechanical/accessories/display_hands/docs/hands_onrobot.jpg)](mechanical/accessories/display_hands/README.md) | [![Asimov 1 Shoes on the robot](mechanical/accessories/shoes/docs/shoes_onrobot.jpg)](mechanical/accessories/shoes/README.md) | [![Asimov 1 sitting on the Asimov 1 Chair](mechanical/accessories/chair/docs/chair_onrobot.jpg)](mechanical/accessories/chair/README.md) |

**[See all accessories →](mechanical/accessories/README.md)**

---

## Fabrication manifest

The fabrication manifest inventories STEP and STL files under `mechanical/ASV1/*/FABRICATION`. Accessories have their own documentation under `mechanical/accessories`. Regenerate the manifest after changing the robot fabrication files, then verify it:

```bash
python3 scripts/generate_fabrication_manifest.py
python3 scripts/generate_fabrication_manifest.py --check
```

## Open-source software source code

The source code of the GPL and LGPL programs in the Asimov robot software, including Menlo's changes to the Linux kernel and U-Boot, is published in [`open-source/`](open-source/README.md).

---

## Roadmap

| Status | Item |
|---|---|
| ✅ | Mechanical CAD — 7 subassemblies |
| ✅ | MuJoCo simulation model |
| ✅ | Electrical wiring harness |
| ✅ | Electrical schematics & PCB files |
| 🔜 | Asimov Edge |
| 🔜 | Locomotion policy |

---

## Work with us

- **Build questions?**: Ask in the [forum](https://forum.menlo.ai) or open a [GitHub Issue](https://github.com/asimovinc/asimov-v1/issues) for bugs and contributions.
- **Deploying Asimov?**: [Talk to us →](mailto:bd@menlo.ai)
- **Supply chain partner?**: If you manufacture actuators, structural components, or electronics and want to be part of the Asimov supply chain, reach out.
[bd@menlo.ai](mailto:bd@menlo.ai)
