# KineXeno | 4-DOF Robotic Arm
![KineXeno 4-DOF Robotic Arm](Drawings/pictures/rendering.png)

KineXeno is a custom four-axis desktop robotic arm built with 3D-printed parts and commercially available hardware.

## Project Overview
I designed and built KineXeno to explore how to make a compact, modular arm at low cost. I tested individual joints on the prototype and used simulation to study kinematics, motion planning, and trajectory control.

### Engineering Skills

`Mechanical Design` `Cycloidal Reducer Design` `Timing Belt Transmission` `Actuator Sizing` `Mechatronics` `FK / IK` `Trajectory Planning` `Embedded Control` `Dynamic Simulation` `System Integration`

### Hands-on Experience

- **Fabrication:** FDM 3D printing, manual filing, sanding, deburring, and heat-set insert installation.
- **Mechanical:** Mechanical assembly, bearing installation, transmission assembly, timing belt tensioning, and prototype fitting.
- **Electrical:** Soldering, wire stripping, ferrule crimping, wire harness fabrication, cable routing, and multimeter testing.
- **Commissioning:** Stepper driver configuration, limit switch testing, homing, and hardware troubleshooting.

### Software & Tools

`SolidWorks` `Bambu Studio` `Arduino IDE` `Python` `NumPy` `MuJoCo` `ROS2` `URDF` `VS Code` `Git / GitHub`

## Design Objectives
- Four revolute joints
- Primarily 3D-printed structure
- Intended applications include trajectory tracking, pick-and-place tasks, and desktop manipulation.

The following design targets have not been verified on the prototype.

- Payload of approximately 0.5 kg
- Maximum reach of approximately 320–350 mm
- Positioning repeatability of ±5 mm

# System Architecture
The diagram shows the proposed system, including features planned for later versions.

![System Architecture](Drawings/pictures/architecture.png)

## Mechanical System
### CAD Assembly
The manipulator consists of four primary revolute joints:
| Joint | Function | Transmission | Gear ratio |
| --- | --- | --- | --- |
| J1 | Base Rotation | Cycloidal Reducer | 15:1 |
| J2 | Shoulder | Cycloidal Reducer | 15:1 |
| J3 | Elbow | Timing Belt | 6:1 |
| J4 | Wrist | Timing Belt | 3:1 |
### Orthographic views
| Front View | Side View |
|:---:|:---:|
| ![Front View](Drawings/pictures/front.png) | ![Side View](Drawings/pictures/side.png) |

| Top View | Section View |
|:---:|:---:|
| ![Top View](Drawings/pictures/top.png) | ![Section View](Drawings/pictures/section.png) |
### Mechanical Design Considerations
- Transmission reduction and joint torque requirements
- Bearing selection and structural support
- Cantilever and yoke loading and mechanical stiffness
- Backlash and positioning accuracy
- Modular assembly and maintenance accessibility
- Design for Assembly and additive manufacturing
## Electrical & Control System
### Electrical Architecture
![Electrical Wiring Diagram](Drawings/pictures/wiring.png)

The control box uses an Arduino Mega and TB6600 stepper motor drivers.

### Control Development

- [x] Designed the four-axis arm in CAD and assembled the physical prototype.
- [x] Built the control box and connected the motors, drivers, and limit switches.
- [x] Tested open-loop rotation of J1.
- [x] Implemented limit switch detection, homing, and red, yellow, and green status lights in the [Arduino firmware](hardware/KineXeno_Homing_V013/KineXeno_Homing_V013.ino).
- [x] Demonstrated preliminary homing of J1, J2, and J4 on the prototype.
- [x] Checked forward kinematics (FK), inverse kinematics (IK), and the Jacobian numerically.
- [x] Exported the [URDF robot description](simulation/ROS2/kinexeno/urdf/kinexeno.urdf) for ROS 2.
- [x] Set up the MuJoCo model and tested joint response with gravity compensation.
- [x] Simulated an unloaded transfer along straight Cartesian segments.

Watch the preliminary hardware tests in [homing video 1](media/homing_01.mp4) and [homing video 2](media/homing_02.mp4).

## Quick Start

With Python 3.12, NumPy, and MuJoCo 4.2.0 installed, run the numerical checks from the repository root.

```bash
cd simulation/MuJoCo/kinexeno
python -m lab01a.verify
```

At zero joint angles, the arm stands upright with the wrist flange at `(0, 0, 552)` mm and the tool center point at `(0, 0, 622)` mm.

The [numerical tests](simulation/MuJoCo/kinexeno/lab01a/README.md#geometry-and-tests) found a maximum FK position difference of 2.38 × 10⁻¹³ mm against the model. The largest position error after an FK-to-IK round trip was 1.12 × 10⁻¹³ mm. The largest difference between analytical and finite-difference Jacobian entries was 7.49 × 10⁻¹⁰ in SI units.

The [MuJoCo joint tests](simulation/MuJoCo/kinexeno/README.md#response-tests) compared [step commands](simulation/MuJoCo/kinexeno/steps.png) with [smoothed commands](simulation/MuJoCo/kinexeno/smooth.png). During the [unloaded transfer](simulation/MuJoCo/kinexeno/lab01a/path.png), peak simulated tool position error rose from 1.79 mm at 18 seconds per cycle to 2.73 mm at 12 seconds.

![Simulated tool tracking and joint torque](simulation/MuJoCo/kinexeno/lab01a/tracking.png)

## Related Projects

- [Robot Control Box](../Robot_Control_Box/README.md) supports the arm and houses its control electronics.
- [Underactuated Adaptive Gripper](../Underactuated_Gripper/README.md) uses spring-assisted fingers to adapt to different shapes.

## Project Status & Lessons Learned

KineXeno V1.0 is archived as a proof of concept. The prototype demonstrated basic joint control and preliminary homing of J1, J2, and J4. The shoulder and elbow transmissions were unreliable under gravity. Reliable four-axis homing, coordinated motion on hardware, payload capacity, and positioning repeatability remain unverified.

The hardware tests showed why transmission engagement, belt tension, assembly tolerances, and access for maintenance matter. Future revisions can reuse the kinematics and simulation models.
