# CLAUDE.md

## What this is

DeltaZ (Alvares, Mannam, Kroemer, Temel - IROS 2022, "DeltaZ: An Accessible Compliant Delta
Robot Manipulator for Research and Education"): a low-cost, 3D-printed, three-servo delta robot
for education. The repository holds the robot's software and design files, not an algorithm:

- `Arduino/DeltaZ_communication/` - firmware (Arduino Uno). `DeltaRobot.{h,cpp}` is the `Delta`
  class: inverse/forward kinematics (after the hypertriangle.com delta-robot tutorial), cylindrical
  workspace test (r <= 30 mm, -75 <= z <= -35 mm), servo commands `-theta + 90`. The sketch parses
  serial commands `HOME`, `GOTO x,y,z`, `ANG a1,a2,a3`, `SF n` at 9600 baud.
- `Arduino/setup_servos/` - sets all servos to 90 deg for assembly.
- `GUI/` - MATLAB App Designer GUI (`*.mlapp`, Windows `.exe`) plus plain kinematics functions
  `deltaIK.m`, `delta_calcAngleYZ.m`, `delta_calcForward.m`, `forwardKinTest.m`.
- `Python/control_delta.py` - host-side `Delta` class (same kinematics) that streams servo angles
  over `/dev/ttyUSB0`; the `__main__` loop turns a potentiometer knob.
- `CAD/` - Fusion 360 sources and STL files for printing. `Images/` - README pictures.

Geometry (all implementations): base `f = 50`, effector `e = 25`, upper arm `rf = 30`,
forearm `re = 60` (mm). Home (all angles 0) is (0, 0, -47.06).

## Build / run (without Docker)

- Firmware: Arduino IDE or `arduino-cli compile --fqbn arduino:avr:uno Arduino/DeltaZ_communication`
  (needs the Servo library), upload, then talk to it at 9600 baud.
- Python: `pip install numpy pyserial`; `python Python/control_delta.py` needs the robot on
  `/dev/ttyUSB0` (the serial port is opened at import time).
- GUI: MATLAB App Designer, or the compiled Windows executable.

## Known quirks in the upstream code

- `Python/control_delta.py`, `delta_calc_angle_yz`: uses the bare name `e`, which
  `from math import *` binds to Euler's number, instead of `self.e = 25`; the Python IK is
  therefore wrong (IK -> FK error up to 90 mm). With `e = 25` it matches the firmware to 2e-5 deg.
- `Python/control_delta.py`: `go_home()` uses `z_safe`, defined only under `__main__`;
  `delta_calc_angle_yz` returns a bare `-1` (not a tuple) for unreachable points.
- `GUI/delta_calcForward.m`: the workspace test is inverted (`> 30`) and the `else` branch is empty,
  so it errors for every point inside the workspace; `forwardKinTest.m` has the correct test.

## Docker

- `Dockerfile` (Ubuntu 22.04, g++, GNU Octave, python3-numpy, arduino-cli 1.1.1 + arduino:avr 1.8.6
  + Servo 1.2.2). Default command runs `docker/demo/run_demo.py`:
  1. compiles both sketches for the Uno with arduino-cli;
  2. runs the firmware `Delta` class on the host (`docker/stubs/Arduino.h`, `Servo.h` stubs,
     `docker/demo/kinematics_host.cpp`): IK -> FK round trip over a 5 mm grid of the workspace;
  3. runs the GUI `.m` kinematics in Octave (`docker/demo/kinematics_octave.m`) on the same grid;
  4. imports `Python/control_delta.py` with a loopback `serial` module (`docker/fake_serial/`),
     checks its IK/FK (as is and with `e = 25`) and its `go_to()` serial command stream.
  Ends with `[demo] RESULT: PASS|FAIL`; CSV outputs go to `$DELTAZ_OUT` or a temp dir.
- `docker build -t deltaz . && docker run --rm deltaz`
