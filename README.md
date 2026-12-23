# STM32 7-DOF Robotic Arm

A 6-DOF robotic arm with a gripper (joints Q1 to Q6, gripper Q7) driven by hobby servos from an STM32F767ZI. The repository contains the bare-metal firmware, a MATLAB control studio with a URDF digital twin and an inverse-kinematics calculator, and the URDF model of the arm.

Robotics course project, Universidad Militar Nueva Granada (Colombia), 2026.

**Status:** the arm performs pick-and-place. Extending it to pick objects from a conveyor belt and sort them by color sensor is in progress.

## Hardware Demos

| Lab Pick-and-Place (STM32F767ZI + OLED) | Colored-Object Pick-and-Place Test |
| :---: | :---: |
| <img src="docs/images/demo_pick_and_place.gif" width="280" alt="7-DOF robotic arm lab pick-and-place demo"> | <img src="docs/images/demo_cap_pick_and_place.gif" width="280" alt="7-DOF robotic arm colored object pick-and-place test"> |
| [Silent MP4](docs/media/pick_and_place_lab_silent.mp4) | [Silent MP4](docs/media/pick_and_place_test_silent.mp4) |

## Control Studio Interface

| 7-DOF Control Station, PWM Scope & OLED Twin | 3D Hybrid URDF + DH Digital Twin |
| :---: | :---: |
| <img src="docs/images/gui_control_station.jpg" width="420" alt="7-DOF control station with PWM oscilloscope and OLED digital twin"> | <img src="docs/images/gui_urdf_digital_twin.jpg" width="420" alt="3D hybrid URDF and DH digital twin in MATLAB"> |

| Wireframe URDF & Cubic-Spline Trajectory Planner | 3D End-Effector Path & Joint Position/Velocity Plots |
| :---: | :---: |
| <img src="docs/images/gui_wireframe_trajectories.jpg" width="420" alt="Wireframe URDF mesh with Jacobian and cubic-spline trajectory planner"> | <img src="docs/images/gui_trajectory_plots.jpg" width="420" alt="3D trajectory path with joint position and velocity curves"> |

## What is in the repository

```
firmware/   STM32F767ZI firmware (Keil uVision project)
matlab/     ControlServosGUI.m, the MATLAB control studio
urdf/       URDF model of the arm and its STL meshes
sensors/    TCS34725 optical color sensor characterization script
docs/       Hardware demo GIFs, silent MP4 videos, gripper check, and sensor plots
```

## Architecture

```mermaid
flowchart LR
  GUI["MATLAB Control Studio<br>(uifigure + uihtml 3D URDF Twin)"] -- "USART2 115200 baud<br>P:q1..q7 / face commands" --> MCU["STM32F767ZI<br>Bare-metal CMSIS C/C++"]
  MCU -- "[ACK_PWM] feedback" --> GUI
  MCU -- "TIM1-TIM4 (50 Hz, 1 us res.)" --> ARM["7-DOF Servos<br>(Q1-Q6 + Gripper Q7)"]
  MCU -- "Bit-banged I2C (PB8/PB9)" --> OLED["OLED Status Display"]
  TCS["TCS34725 RGB Sensor<br>(LED on/off differential)"] --> MAT["MATLAB Calibration &<br>Chromaticity Classifier"]
```

## Firmware

- Bare-metal C/C++ on CMSIS register definitions, without the HAL: GPIO, timers and USART are configured directly through registers.
- Seven PWM channels at 50 Hz (20 ms period) with 1 us resolution. Pulse widths are clamped to 500 to 2500 us.
- Serial command interface on USART2 at 115200 baud.
- An I2C OLED display (bit-banged on PB8/PB9) that shows an animated face with selectable emotions.

| Joint | Pin | Timer channel | Role |
| --- | --- | --- | --- |
| Q1 | PA0 | TIM2_CH1 | Base |
| Q2 | PA6 | TIM3_CH1 | Shoulder |
| Q3 | PD14 | TIM4_CH3 | Elbow |
| Q4 | PD15 | TIM4_CH4 | Wrist pitch |
| Q5 | PE9 | TIM1_CH1 | Wrist roll |
| Q6 | PE11 | TIM1_CH2 | Wrist yaw |
| Q7 | PE13 | TIM1_CH3 | Gripper |

### Serial protocol

| Command | Effect |
| --- | --- |
| `P:q1,q2,q3,q4,q5,q6,q7` | Sets the pulse width in microseconds for each servo. The board answers `[ACK_PWM] ...` with the values it applied. |
| `1`/`f`, `2`/`n`, `3`/`t`, `4`/`o`, `5`/`w` | Sets the OLED face: happy, neutral, sad, surprised, wink. |

### Build

Open `firmware/Brazo.uvprojx` in Keil uVision, install the STM32F7 device family pack when prompted (target `STM32F767ZITx`), then build and flash.

## MATLAB control studio

`matlab/ControlServosGUI.m` is an app that talks to the board over the serial port. It was developed with MATLAB R2026a.

- Sends servo frames to the firmware, one angle per joint between -90 and +90 degrees mapped to 500 to 2500 us, with a per-servo calibration table (minimum, zero and maximum pulse).
- Software safety limit on Q3.
- Loads the URDF model from the `urdf/` folder and shows a digital twin of the arm. Without a serial connection the app runs in offline mode and only moves the twin.
- Inverse-kinematics calculator: an analytical solution for the end-effector position from the base angle and the first links, with both elbow-up and elbow-down branches.

To run it, open MATLAB in the `matlab/` folder and call `ControlServosGUI`.

## Gripper Model and Sensor Characterization

### Parallel Gripper (Q7) Verification

<p align="center"><img src="docs/images/gripper_q7_motion.png" width="620" alt="Gripper Q7 motion at 0, -45, and -90 degrees"></p>

### TCS34725 RGB Color Sensor Characterization (`sensors/tcs34725/caracterizar_tcs34725.m`)

Each reading is taken differentially with the onboard illumination LED turned off and then on. Subtracting the ambient reading removes room-light interference so that presence detection relies solely on light reflected by the part. The script evaluates integration-time linearity, defines a geometric-mean presence threshold, and trains a chromaticity classifier (`r, g, b`).

| Chromaticity Space | Confusion Matrix |
| :---: | :---: |
| <img src="docs/images/tcs34725_chromaticity.png" width="380" alt="TCS34725 chromaticity plot"> | <img src="docs/images/tcs34725_confusion.png" width="380" alt="TCS34725 confusion matrix"> |

| Part Presence Detection | Integration-Time Linearity |
| :---: | :---: |
| <img src="docs/images/tcs34725_presence.png" width="380" alt="TCS34725 part presence threshold"> | <img src="docs/images/tcs34725_linearity.png" width="380" alt="TCS34725 linearity sweep"> |

## Known limitations

- The inverse kinematics solves position only. The wrist joints Q4 to Q6 are held at fixed angles, so end-effector orientation is not solved.
- Servo positions are commanded open loop through the servos' own PWM interface.
- Conveyor-belt picking and color sorting are not finished.

## Author

Juan Manuel Moreno Toledo, Mechatronics Engineering, Universidad Militar Nueva Granada.
