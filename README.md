# STM32 7-DOF Robotic Arm

A 6-DOF robotic arm with a gripper (joints Q1 to Q6, gripper Q7) driven by hobby servos from an STM32F767ZI. The repository contains the bare-metal firmware, a MATLAB control studio with a URDF digital twin and an inverse-kinematics calculator, and the URDF model of the arm.

Robotics course project, Universidad Militar Nueva Granada (Colombia), 2026.

**Status:** the arm performs pick-and-place. Extending it to pick objects from a conveyor belt and sort them by color sensor is in progress.

## What is in the repository

```
firmware/   STM32F767ZI firmware (Keil uVision project)
matlab/     ControlServosGUI.m, the MATLAB control studio
urdf/       URDF model of the arm and its STL meshes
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

## Known limitations

- The inverse kinematics solves position only. The wrist joints Q4 to Q6 are held at fixed angles, so end-effector orientation is not solved.
- Servo positions are commanded open loop through the servos' own PWM interface.
- Conveyor-belt picking and color sorting are not finished.

## Author

Juan Manuel Moreno Toledo, Mechatronics Engineering, Universidad Militar Nueva Granada.
