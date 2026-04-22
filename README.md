# Chess-Playing Robotic Arm (SCARA Configuration)

This repository contains the firmware for a SCARA-style robotic arm designed to play a pre-defined 4-move checkmate (Scholar's Mate). 

## Technical Overview
The project implements control in Cartesian space, fulfilling the requirement for local inverse kinematic (IK) computations on the microcontroller for real-time movement control.

### Key Features
* **Cartesian Control:** Instead of joint-space movement, the arm is commanded via (X, Y, Z) coordinates.
* **Local Inverse Kinematics:** Trigonometric IK solver runs locally on the Arduino to calculate base and elbow angles in real-time.
* **Smooth Interpolation:** Implements simultaneous joint movement using sine-wave easing for fluid motion.
* **Hardware:** PCA9685 PWM Servo Driver, Arduino-based controller, SCARA-style arm geometry.

## Requirements
* [Adafruit PWM Servo Driver Library](https://github.com/adafruit/Adafruit-PWM-Servo-Driver-Library)

## Usage
1. Calibrate the Base and Elbow pulse ranges in the code constants (`BASE_0_DEG_PULSE`, etc.).
2. Connect the PCA9685 to your I2C pins.
3. Update chessboard coordinates (e2, e4, f7, etc.) in the `Chess Logic` section.
4. Upload and execute.

## Calibration Notes
- Home position is set to (150, 300, 300).
- The arm uses a SCARA-style kinematic model with an upper arm ($L_1$=220mm) and forearm ($L_2$=128mm).
