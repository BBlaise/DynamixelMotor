# DynamixelMotor

A header-only C++ wrapper for reading and controlling DYNAMIXEL motors from Teensy and Arduino projects. It provides shaft position in degrees, velocity in degrees per second, and current feedback in milliamps where supported.

## Why this class exists

ROBOTIS's `Dynamixel2Arduino` class represents a connection to the DYNAMIXEL bus. It sends and receives protocol packets, finds motors by ID with `ping()`, reads and writes control-table items, and provides convenience functions such as `getPresentPosition()` and `setGoalVelocity()`. The same driver object can address several motors on a bus by passing a motor ID to each call.

`DynamixelMotor` builds on that bus-oriented API with an object for each actuator. Each object holds a reference to the shared driver, its own motor ID and configuration, command targets, recent readings, and any state needed by its position controller. A robot application can work with a named object such as `elbow_motor`, call `elbow_motor.readPosition()`, and store a new target with `elbow_motor.setGoalPosition()`. The application calls `actuate()` when it is ready to send the command or update the host-side control loop. Several motor objects can share one driver when they are on the same bus and have distinct IDs.

This layout keeps motor-specific details out of higher-level code such as joint control and trajectory tracking. The controller can work in degrees and degrees per second, define a joint zero with a software offset, and choose between the actuator's internal position loop and a position loop running on the microcontroller. The shared ROBOTIS driver remains available for bus diagnostics, model-specific registers, and commands outside the wrapper's implemented modes.

## What a DYNAMIXEL motor does

A DYNAMIXEL is a smart actuator with an onboard controller. The host sends commands and reads feedback over a serial bus. Each model exposes a **Control Table** that defines its settings, goals, and measured values.

| Function | How it is used |
| --- | --- |
| Torque enable | Enables or disables motor output. The wrapper disables torque when switching control modes. |
| Position control | The actuator drives toward an angle using its internal controller. The wrapper's native position mode selects extended position mode for multi-turn commands. |
| Velocity control | The actuator regulates shaft speed. The wrapper can send a speed directly or calculate one from position error on the microcontroller. |
| Current control | Models that support it can regulate motor current. The XH540 example sends current commands through `Dynamixel2Arduino` and reads current through the wrapper. |
| Motion profiles and gains | Motion profile settings shape the move, and controller gains tune how the actuator responds. Check the model's control table for supported fields and units. |
| Feedback | The host can read shaft position and velocity, plus current and other values where the model exposes them. |

ROBOTIS references:

- [DYNAMIXEL product overview](https://emanual.robotis.com/docs/en/dxl/) for actuator families and model documentation.
- [XL430-W250-T manual](https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/) for the TTL model used in the position, velocity, and feedback examples.
- [XH540-W150-T/R manual](https://emanual.robotis.com/docs/en/dxl/x/xh540-w150/) for operating modes, current control, and interface variants. The current example uses the RS-485 **R** variant.
- [DYNAMIXEL Protocol 2.0](https://emanual.robotis.com/docs/en/dxl/protocol2/) for device IDs, instruction packets, and status responses.

## Configuration structs

| Struct | What it contains |
| --- | --- |
| `DriverConfig` | Bus settings shared by the motors on a connection. Pass the transmit direction pin, baud rate, and protocol version to `configureDriver()`. |
| `DynamixelConfig` | Per-motor settings, including the model and bus ID, mode selections, direction, profile velocity and acceleration, and velocity limit. Profile values correspond to the motor's control-table settings. The wrapper uses the configured velocity limit to clamp the host-side position PID output. Apply the desired control mode explicitly during setup. |
| `DynamixelGains` | Per-motor tuning values. `kP_vel` and `kI_vel` describe the actuator's internal velocity loop, and `kP_pos`, `kI_pos`, and `kD_pos` describe its internal position loop. The `kP_ang`, `kI_ang`, and `kD_ang` values tune the position PID running on the microcontroller. |

See [motor_instances.h](include/motor_instances.h) for the shared driver settings and the XL430 and XH540 configurations used by the examples.

## Install

Install the board core for your target and the required [ROBOTIS Dynamixel2Arduino library](https://github.com/ROBOTIS-GIT/Dynamixel2Arduino), which provides `Dynamixel2Arduino.h`.

Add [DynamixelMotor.h](src/DynamixelMotor.h) to your project's include path. To build an example, add [motor_instances.h](include/motor_instances.h) to that path as well and build one example at a time.

## Usage

Start with [read_sensors.cpp](examples/read_sensors.cpp). It configures the motor bus on `Serial1` and prints position and velocity once per second at 115200 baud.

Set the direction pin, bus baud rate, protocol version, and motor ID in `motor_instances.h` to match your setup. The examples use an XL430-W250-T with a half-duplex TTL interface or an XH540-W150-R with a half-duplex RS-485 interface.

For position control, select `CTRL_POSITION_NATIVE` to let the actuator run the position loop. Select `CTRL_POSITION_VELPID` to have the microcontroller calculate a velocity command from the position error while the actuator regulates speed. In that mode, set the PID timestep in seconds and call `actuate()` at that interval. The [position example](examples/position_control.cpp) shows both paths.

## Examples

- [Read sensors](examples/read_sensors.cpp) reads XL430 shaft position and velocity.
- [Velocity control](examples/velocity_control.cpp) runs an XL430 at a fixed speed, reports its measured speed, and stops it.
- [Position control](examples/position_control.cpp) moves an XL430 by 15° using native position control or a Teensy-side PID loop.
- [Current control](examples/current_control.cpp) sends a brief XH540 current pulse through `Dynamixel2Arduino` and reads the measured current through the wrapper.
