# Simulation Model

URDF and MuJoCo (MJCF) models for Asimov v1, built for locomotion policy training and hardware-in-the-loop testing. Two configurations of the same robot:

| | `asimov_1_25dof` | `asimov_1_27dof` |
|---|---|---|
| Hinge joints | 25 | 39: 27 body joints, 2 gripper drivers, 10 coupled gripper joints |
| Gripper coupling | — | 10 equality constraints (from the URDF `<mimic>` joints) |
| STL meshes | 28 | 46 |

## Contents

```
urdf/asimov_1_27dof.urdf    27-DOF model
urdf/asimov_1_25dof.urdf    25-DOF model
xmls/asimov_1_27dof.xml     MuJoCo model of each
xmls/asimov_1_25dof.xml
assets/meshes/              STL meshes, shared by both configurations
motors.yaml                 motor specs by part number: armature, torque, speed, friction
```

Each actuated joint in the URDFs names its motor (`motor="<part number>"`), and `motors.yaml` holds that motor's parameters: read the two together. All mesh paths are relative to the model files.

What the MuJoCo XMLs contain:

- **Floating base** (`floating_base` free joint); the robot starts standing on the floor.
- **No actuators.** The XMLs define none; the training sim configures them. Each actuated joint carries the `armature` and `frictionloss` of its motor in `motors.yaml`, and an `actuatorfrcrange` from the URDF effort limit.
- **Friction-tuned foot contacts:** box collision geoms on the soles (class `foot`, friction 0.6), and `left_foot` / `right_foot` sites at the centre of each sole.
- **IMU:** an `imu` site (LSM6DSV on the motion control board) with gyro, velocimeter, accelerometer and orientation sensors, plus root angular momentum.
- Standalone physics options, a floor, lights and cameras for the MuJoCo viewer. The training sim sets its own physics options.

## Usage

From this folder:

```bash
python3 -m mujoco.viewer --mjcf=xmls/asimov_1_25dof.xml
python3 -m mujoco.viewer --mjcf=xmls/asimov_1_27dof.xml
```

Every URDF passes `check_urdf` (urdfdom) and an inertia check, and every model loads in [MuJoCo](https://mujoco.org/) 3.17.0.

## Resources

- [Locomotion Control guide](https://github.com/asimovinc/cyclotron) — policy training and evaluation (cyclotron)
- [Discord](https://discord.gg/HzDfGN7kUw) — questions and discussion
