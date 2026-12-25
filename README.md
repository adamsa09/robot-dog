# Robot dog

![CAD render of the robot dog](assets/robot-dog-cad.png)

A 3D-printed quadruped with 12 servos, 3 per leg, by Adam Sarhan and Lucas Dauth.

## Demo

[![One leg moving, driven by the finished PCB](assets/leg-demo.gif)](assets/leg-demo.mp4)

*One v2 leg moving with a PS5 controller, driven through the finished PCB. Click the preview for the full video ([`assets/leg-demo.mp4`](assets/leg-demo.mp4)).*

## Status

- The first leg is mounted on the body and calibrated.
- PCB is fabricated, mounted and tested: the first leg runs on it (see the demo above).
- Firmware drives all three joints of a leg, including the sideways abductor/adductor joint. Next: calibrating the other three legs. Once that is complete, full assembly can begin.

## Mechanical design

The robot is modelled in Onshape and 3D printed. They have gone through two designs:

- **v1, belt drive:** a timing belt carried the knee servo's motion down to the knee, so each servo angle mapped straight onto a joint angle.
- **v2, double parallelogram:** both leg servos sit at the top of the leg, and a double-parallelogram linkage drives the knee. The IK for this leg is in `robot-dog-firmware/lib/IK/IK.cpp`, and its math is in [`report-leg-v2.pdf`](report-leg-v2.pdf).

The electronics plate is modelled around the STEP export of the KiCad board, so the PCB's screw holes and the servo driver line up with the frame.

## Electronics

![Render of the wiring from the battery through both buck converters to the PCB](assets/wiring-render.png)

*Render of the planned wiring. The battery, plug and fuse holder are generic models, and the ESP32 and servos aren't shown.*

- **Controller:** an ESP32 (NodeMCU-32S) runs the firmware.
- **Servo driver:** a PCA9685 board sends the PWM signals and talks to the ESP32 over I2C (SDA on GPIO21, SCL on GPIO22). Its logic runs on 3.3 V.
- **Power:** 12 V comes in and goes to two buck converters. The 20 A one feeds the 6.8 V servo rail, a copper pour on the PCB sized for 20 A. The small one gives the ESP32 its 5 V.

The KiCad project and its STEP export are in `pcb/`.

## Firmware

The firmware is a PlatformIO project in `robot-dog-firmware/`. Each environment builds one entry point:

| Environment | What it does |
|---|---|
| `16ch-servo` | Moves any of the 16 channels to an angle you type over serial (`<channel>,<angle>`), for testing servos. |
| `ik` | Moves the front left foot to an `x,z` or `x,y,z` point you type over serial, for calibration. |
| `directdrive` | Walking gait for the v1 leg. |
| `parallelogram` | Walking gait for the v2 leg. |

To flash the v2 gait:

```sh
cd robot-dog-firmware
pio run -e parallelogram -t upload
```

The gait builds pair with one PS5 controller by its Bluetooth MAC address, so put your controller's address in `ps5.begin()` first.

### How it walks

- **Controls:** the left stick sets walking speed, and Triangle switches between the home pose and standing.
- **Gait:** a trot. Diagonal legs move together, half a cycle apart from the other pair, and one cycle takes 2 s at normal speed.
- **Foot path:** each foot follows 4 keyframes, and the firmware interpolates linearly between them.
- **Inverse kinematics:** closed-form trigonometry turns each foot position into servo angles.

[`report-leg-v2.pdf`](report-leg-v2.pdf) has the IK and gait math for the v2 leg. Its source is `report-leg-v2.typ`.

[`report-leg-v2-3d.pdf`](report-leg-v2-3d.pdf) adds the sideways axis to the v2 leg's IK. Its source is `report-leg-v2-3d.typ`.

[`report-leg-v1.pdf`](report-leg-v1.pdf) has the IK and gait math for the v1 leg. Its source is `report-leg-v1.typ`.

## Layout

```
robot-dog-firmware/   PlatformIO firmware (src/, lib/, include/config.h)
pcb/                  KiCad project and STEP export
assets/               renders and diagrams
report-leg-v1.pdf     IK and gait math (v1 leg)
report-leg-v2.pdf     IK and gait math (v2 leg)
report-leg-v2-3d.pdf  3D IK math with the sideways axis (v2 leg)
```
