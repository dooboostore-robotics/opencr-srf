English · [한국어](architecture_KO.md)

# Architecture

> **Summary**: `OpenCrNode` runs one board. `OpenCrHardware` talks to the firmware in text lines: its own thread reads them, the control loop writes them. `OpenCrControl` offers the wheels and the arm to the controllers, `OpenCrImuSensor` publishes `imu`, and `TorqueNode` lets other nodes switch the motors on and off. When the lines stop, the firmware stops the wheels by itself. Topics and parameters are in the [README](../README.md), the lines in [messages](messages.md).

## Parts

```mermaid
flowchart LR
    CM["DeviceManager"] <--> CO
    subgraph N["OpenCrNode"]
        CO["OpenCrControl"]
        IM["OpenCrImuSensor"]
        TI["diagnostics<br/>timer"]
    end
    TN["TorqueNode"] <--> DEV
    CO <--> DEV["OpenCrBaseHardware"]
    DEV --> IM
    DEV --> TI
    DEV --- SER["OpenCrHardware"]
    DEV -.- SIM["SimulatedOpenCrHardware"]
    SER <-->|text lines| FW["firmware"]
```

| Part | Code | What it does |
|---|---|---|
| node | `OpenCrNode` | Parameters, starts the device, registers the two below, `diagnostics` |
| hardware interface | `OpenCrControl` | Joint states and commands for srf-control |
| sensor | `OpenCrImuSensor` | Publishes the newest IMU line |
| torque | `TorqueNode` | The `set_torque` services and the torque state at 20 Hz; create it yourself |
| E-STOP | `EStopNode` | Its services and state, for any `Hardware`: `0` takes the torque away, `1` keeps it; create it yourself. The lock itself is in `OpenCrBaseHardware` |
| interface | `OpenCrBaseHardware` | What all of them talk to |
| device | `OpenCrHardware` | Serial port, wheel speeds, holding the arm target, reconnecting |
| line helpers | `opencr_protocol.hpp` | Parsing and formatting, `GyroBias`; no serial port, so they are tested alone |
| stand-in | `opencr_srf::simulator::SimulatedOpenCrHardware` | The same interface, fed by srf-simulator |
| firmware | `firmware/turtlebot_opencr` | Runs the motors, has its own watchdogs |

## Threads

| Thread | Runs | Notes |
|---|---|---|
| reader | `OpenCrHardware::reader_loop` | Waits at most 100 ms for bytes, parses the lines, opens the port again |
| control loop | `context.devices()` → `OpenCrControl::read`, `write` | One thread for all controls of the app, 0.02 s each by default. `write` also sends the lines |
| sensor loop | `context.devices()` → `OpenCrImuSensor::read` | One thread for all sensors of the app, every `imu_period` |
| callbacks of `OpenCrNode` | its strand | The diagnostics timer and parameter changes |
| callbacks of `TorqueNode` | its strand | The two services and the 20 Hz timer |

With simulated time the two loops have no thread of their own: the thread that moves the time runs them.

## Flow

A command, then the cable comes out:

```mermaid
sequenceDiagram
    participant C as controllers
    participant O as OpenCrControl
    participant S as OpenCrHardware
    participant B as OpenCR
    loop 20 Hz
        B->>S: S, I and M lines
    end
    loop every 0.02 s
        O->>S: read the newest state
        O->>C: joint states
        C->>O: wheel and arm commands
        O->>S: write, tick
        S->>B: C line: wheel speeds
        opt arm target changed, or 300 ms passed
            S->>B: A line: arm target
        end
    end
    B--xS: cable out
    Note over B: 0.5 s without C: wheels stop<br/>1.5 s without A: arm holds its pose
    Note over S: closes the port
    Note over C,O: joint states keep their last values
    loop about every second until it opens
        S->>B: open the port
    end
    Note over S: torque unknown until it is sent again
    S->>B: C line, no arm target until a new command
```

- A line that cannot be parsed is dropped and counted in `bad_lines`; an unknown line of numbers is ignored.
- The control loop writes in every cycle, also when no controller changes the command: then the last wheel speed is sent again. So a controller must set 0 itself when its own input stops. `command_timeout` of `OpenCrHardware` only helps a program that calls `write()` and `tick()` itself; when the control loop stops, the firmware's watchdog stops the wheels.
- The arm gets nothing until a controller has written a real target and the board has reported an arm. New targets go out at most every 0.05 s.
- Arm targets are sent again every 300 ms, even when the command source is gone. Otherwise the firmware would take the sagged pose as the new target after 1.5 s.
- After the torque was switched or the port was opened again, the command the controller still repeats is held back, joint by joint, until it changes (`StaleArmCommand`). So the arm does not jump back to an old pose. While the port is closed, and until joint1 … joint4 have all reported their position (at start and after a reopened port), `OpenCrControl::read()` returns `false`: `JointTrajectoryControllerNode` sends nothing, a running trajectory ends as canceled and is not resumed. Without an arm it always returns `false`; the wheels do not depend on it. The wheels follow the next `cmd_vel`.
- **Known limit**: an object in the gripper may be dropped by an unplug. After 1.5 s without a command the firmware also takes the present gripper position as its target, and the driver does not close it again by itself: dropping is less dangerous than repeating an old target.
- While the wheels stand still (below 0.02 rad/s, from the tenth IMU line on), `GyroBias` follows the gyro's offset and subtracts it.
- The IMU message is stamped when the sensor loop picks the line up.
- `stop()` sends `C,0,0`, ends the reader thread and only then closes the port.

`diagnostics` is worked out anew each time:

| Level | Message | When |
|---|---|---|
| 0 ok | `ok` | |
| 1 warning | `no board status yet` · `board status is stale` | the port is open, but no `S` line came yet, or the last is older than `data_timeout` |
| 2 error | `not connected` | the port is not open |

## States

The firmware does not report torque. The driver remembers what it sent, for each arm joint and for the wheels:

```mermaid
stateDiagram-v2
    [*] --> unknown
    unknown --> on: sent on
    unknown --> off: sent off
    on --> off: sent off
    off --> on: sent on
    on --> unknown: link reopened or send failed
    off --> unknown: link reopened or send failed
```

- An arm torque line counts as failed as long as the board has not reported an arm: the firmware ignores it then.
- Rebooting an arm motor leaves that joint on.
- `arm_torque()` is on when at least one joint is on, off when all five are off.
- `TorqueNode` publishes `unknown` too when the board is not connected or its last status is older than `data_timeout` (0.15 s).

## Messages

The serial lines and the `buzzer` service are defined here, see [messages](messages.md). The rest comes from [srf-engine](https://github.com/dooboostore-robotics/srf-engine) (`srf_engine/msgs.hpp`), with the fields of the ROS 2 messages: `sensor_msgs/Imu`, `diagnostic_msgs/DiagnosticArray`, `std_msgs/String`, `std_srvs/SetBool`.
