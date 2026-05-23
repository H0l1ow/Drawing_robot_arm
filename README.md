# Arduino Drawing Robot with Inverse Kinematics

This project is an Arduino-based drawing robot built from a single three-servo robotic leg. The mechanism works as a simple robotic plotter: the end of the leg holds a pen and follows predefined trajectories to draw shapes on a flat surface.

The robot uses inverse kinematics to convert Cartesian coordinates into servo angles. Instead of manually controlling each servo angle, the program defines drawings as a list of points in 3D space: `X`, `Y`, `Z`, and movement duration.

## Features

- Control of a 3-servo robotic leg
- PCA9685 PWM servo driver support
- Inverse kinematics for Cartesian movement
- Smooth motion using the `Ramp` library
- Serial Monitor command interface
- Predefined drawings:
  - `XD`
  - house
  - star
  - "CHCE 5!"
  - tic-tac-toe board
- Interactive tic-tac-toe drawing mode:
  - draw `X` in fields `1-9`
  - draw `O` in fields `1-9`
- Global drawing offset correction for X and Y axes

## Hardware Used

- Arduino board
- PCA9685 PWM servo driver
- 3 servo motors
- External power supply for servos
- Jumper wires
- Mechanical robotic leg structure
- Pen or marker attached to the end effector
- Computer with Arduino IDE

## Libraries

The project uses the following Arduino libraries:

```cpp
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>
#include <Ramp.h>