English · [한국어](README_KO.md)

# opencr-srf

**One cable for wheels, arm and gyro.** The driver for the ROBOTIS OpenCR 1.0 board, with the firmware that runs on it. For a TurtleBot3 Waffle Pi with an OpenMANIPULATOR-X arm. [See it on the site](https://dooboostore-robotics.github.io/package/opencr-srf).

![Panel with battery voltage, wheel temperature and current, link state and a beep button](docs/images/front/hero.jpg)

*The board in the web viewer: battery, wheels, link, and a button that beeps. Simulation.*

| One node | The cable can come out | Same code in the simulator |
|---|---|---|
| Create `OpenCrNode`. Wheels, arm, gripper, IMU and buzzer are there. | It connects again by itself when the board is back. | A simulated board takes the place of the real one behind the same interface. |

## Try it: without a board

A test plays the board over a virtual serial port. It reads states, sends a wheel command, cuts the line and connects again:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j 4
SRF_TEST_FILTER=pty ./build/opencr_srf_tests
```

```text
running 13 tests
[ OK ] opencr_serial_pty_roundtrip
all tests passed (1 ran)
```

[Getting started](#getting-started) lists what to install first. With a real board, continue at [Use it in your srf project](#use-it-in-your-srf-project).

## What is inside

ROBOTIS **OpenCR 1.0** board driver for [srf](https://github.com/dooboostore-robotics/srf), the ROS 2–style C++ robotics framework, together with the board firmware it talks to.

Built for a TurtleBot3 (Waffle Pi) base with an OpenMANIPULATOR-X arm: two DYNAMIXEL wheels, a 4-joint arm with a gripper, the on-board IMU and buzzer.

| Layer | Class | What it does |
|---|---|---|
| **Node** | `opencr_srf::OpenCrNode` | **The one thing to create.** Starts the board link, registers the hardware interface with the app's `srf_control::ControlManager` ([srf-control](https://github.com/dooboostore-robotics/srf-control)) and the IMU with `context.sensors()`; unregisters on destruction. Configured through srf parameters. |
| Device | `opencr_srf::OpenCrHardware` | USB serial link to the firmware: wheel speeds by inverse kinematics, arm targets, torque, reboot, buzzer; a reader thread parses state, IMU and errors; reconnects on unplug. |
| Device interface | `opencr_srf::OpenCrBaseHardware` | What the nodes talk to. Implement it to plug in a simulator stand-in. |
| Line protocol | `opencr_protocol.hpp` | Pure parse/format helpers for the firmware's text lines, gyro-bias tracking, stale arm command filter. Unit-tested. |
| Control node | `opencr_srf::OpenCrControl` | An `srf_control::Control` (ros2_control-style hardware interface) exposing the joint state and command interfaces below. |
| Sensor node | `opencr_srf::OpenCrImuSensor` | An `srf_engine::sensor::Sensor` that publishes `srf_engine::msgs::Imu`. |
| Firmware | `firmware/` | The Arduino sketch for the OpenCR board and its build/upload scripts — see [firmware/README.md](firmware/README.md). |

## Flow

```mermaid
flowchart LR
    CT["controllers<br/>(srf-control)"] <-->|"commands, joint states"| N["OpenCrNode"]
    T["TorqueNode"] --> D
    N <--> D["OpenCrHardware"]
    D <-->|"USB, text lines"| B["OpenCR<br/>firmware/"]
    B <--> M["wheels, arm<br/>IMU, buzzer"]
    S["simulator"] -.-> N
    N -->|"imu, diagnostics"| V["localization<br/>viewer"]
```

Parts, threads, the way of a command and what happens after an unplug: [architecture](docs/architecture.md). The fields of the serial lines and of the `buzzer` service: [messages](docs/messages.md).

## Interfaces and topics

`OpenCrControl` exports (names follow the TurtleBot3 manipulation URDF):

| Joint | State interfaces | Command interface |
|---|---|---|
| `wheel_left_joint`, `wheel_right_joint` | `position`, `velocity` | `velocity` [rad/s] |
| `joint1` … `joint4`, `gripper_left_joint` | `position`, `velocity`, `effort` (motor current, A) | `position` [rad, gripper m] |
| `gripper_right_joint` | `position` (mirrors the left finger) | — |

Arm commands start as NaN, so the arm holds its pose until a controller writes a real target.

**Torque** is switched on the device, not through an interface: `set_arm_torque(bool)`, `set_arm_torque_joints(...)` and `set_wheel_torque(bool)`. Off means the joint moves freely by hand (an arm falls: hold it). `arm_torque()` and `wheel_torque()` return what was last sent on this connection, or `nullopt` when it is unknown. The firmware does not report torque, so this is not a measurement.

| What happens | Wheels | Arm |
|---|---|---|
| Commands keep coming while the torque is off | stays off (`C` writes only the velocity goal) | stays off (`A` skips joints that are off) |
| The board starts or restarts | **on** | **on**, holds the current pose |
| The USB link is reopened without a restart | as it was | as it was |
| Motor reboot | `R` keeps the last `T` state | `AR` switches the rebooted joints **on** |

After a reopened link the state is therefore unknown until torque is sent again. The arm holds the pose it has then: the old target is not sent again, each joint waits for a new command, and an arm trajectory that was running ends as canceled. An object in the gripper may be dropped (known limit). The wheels follow the next `cmd_vel`.

`opencr_srf::TorqueNode(context, device)` (`opencr_srf/nodes/torque_node.hpp`) offers this to other nodes: services `arm/set_torque` and `wheel/set_torque` (`std_srvs/SetBool`), and `arm/torque_state` · `wheel/torque_state` (`std_msgs/String`: `on`, `off`, `unknown`) at 20 Hz. The state turns `unknown` when the board status is older than `data_timeout` (0.15 s), so it doubles as the board's heartbeat — [srf-teleop](https://github.com/dooboostore-robotics/srf-teleop)'s leader_follower listens to it.

| Topic (default) | Type | Frame | Rate |
|---|---|---|---|
| `imu` | `Imu` | `imu_link` | as fast as the board sends it (~20 Hz) |
| `diagnostics` | `DiagnosticArray` | — | 1 Hz: the board's health, see [below](#use-it-in-your-srf-project) |

## E-STOP

One stop for the whole robot. A person presses it, on a screen or with a button of its own; a robot always starts with it off. A number says how far it goes:

| Sent | In code (`srf_engine::hardware::EStop`) | Button of the viewers | What it does |
|---|---|---|---|
| `0`, or nothing | `ReleaseTorque` (default) | **E-STOP** | **All torque goes**: the arm falls, the gripper lets go of what it holds, the wheels roll freely |
| `1` | `HoldTorque` | **E-PAUSE** | The robot stops where it is and **keeps its torque** |

Anything else counts as `0`. `0` goes over `1`; `1` does not go over `0`, so the torque does not come back.

`opencr_srf::EStopNode(context, device)` (`opencr_srf/nodes/e_stop_node.hpp`) offers it; create it next to `OpenCrNode`. It works with every `srf_engine::hardware::Hardware` that implements `e_stop(level)`, `e_stop_reset()` and `e_stop_level()`: how the motors stop is up to the device. The [srf-viz](https://github.com/dooboostore-robotics/srf-viz) viewers have the buttons in the window that chooses the apps.

| Name | Type | What it does |
|---|---|---|
| `hardware/e_stop_trigger` | `std_msgs/String` (the number) → `std_srvs/Trigger` response | Presses it, and answers whether it is on |
| `hardware/e_stop_signal` | `std_msgs/String` (the number) | Presses it too, for a button or a node that only sends. There is no answer: look at `hardware/e_stop`. A topic goes to every connected robot unless it is sent to one, and a played recording that has it presses as well |
| `hardware/e_stop_reset` | `std_msgs/String` → `std_srvs/Trigger` response | Resets the press that the request names (what `hardware/e_stop_press` told). Any other press is refused |
| `hardware/e_stop_press` | `std_msgs/String`, latched, every 0.5 s | The name of the last press. Every press gets a new one, also while the E-STOP is on, and none comes back after a restart of the app |
| `hardware/e_stop` | `std_msgs/Bool`, latched, every 0.5 s | Tells whether it is on. Publishing it changes nothing |
| `hardware/e_stop_level` | `std_msgs/String`, latched, every 0.5 s | Tells the number: `0`, `1`, or an empty text while it is off. Publishing it changes nothing |

| While it is on | `0` (E-STOP) | `1` (E-PAUSE) |
|---|---|---|
| Wheels | no torque: a robot that drives rolls out, and it rolls on a slope | speed 0, held |
| Arm | no torque: **it falls** | holds the pose it had at the press |
| Gripper | no torque: lets go | keeps its grip |
| Action goals of this app | canceled, also those sent meanwhile; `trajectory_execution_event` `"stop"` goes to this app only, for missions and pilots | the same |
| Motor reboot (`reboot_arm`) | refused: a rebooted joint gets its torque | refused: it moves back by itself |
| Torque off (`arm/set_torque`, `wheel/set_torque`, single joints) | taken: it stays off after the reset | refused: the arm would fall and the wheels roll |
| Torque on | refused | reaches only the arm joints that are off. A joint that is on is left alone, or the gripper would lose its grip. When the state is unknown (after a start or a reconnect) it is refused |
| The board is plugged in again | the torque goes at once | the arm holds the pose of the press |

**The reset after `0` switches the torque on again**, at the pose the robot has then, not at the old target. What had no torque at the press (an arm that a person guides) stays without. Without a connected board the reset is refused, because the torque could not come back.

**A person is caught in the arm:** press the E-STOP. The arm falls, so hold it.

**Commands that stop coming are not a stop:** the wheels stop and the arm keeps its torque and its pose.

After the reset nothing goes on by itself: goals are gone, and what is still commanded from before the reset moves nothing. The wheels first need one zero command: let go of the stick for about a second and push it again (a canceled drive ends with a zero, the controller writes one 0.5 s after the last `cmd_vel`, and a velocity smoother needs up to 0.5 s to come down to it). The arm takes a target that changes after 0.5 s without a change. While a canceled goal has not ended yet the reset is refused at once and names it: reset again when it has ended.

The reset is also refused, with `still commanded: arm_joint_command`, while something still commands a motion: a slider that is held, a stick, a `topic pub`, another program. Let go of it and reset again 2 s after the last command. It looks at the topics that come in (parameters `cmd_vel_topics`: `cmd_vel`, `cmd_vel_teleop`; `arm_command_topics`: `arm_joint_command`), so what goes through a mux counts too. Wheel commands of 0 do not count. **Not seen:** a command that is repeated less often than every 2 s, or a program that was quiet for more than 2 s and starts again. After the reset its next message counts as a new command and moves the robot, so stop such a program first.

A reset that was sent before the last press (a slow link, another screen) is refused too, however late it arrives. An E-STOP that the device pressed itself counts as a press with a name of its own, so a reset of an older press does not lift it. A press without a connected board answers so: the lock holds, but nothing reached the motors.

The press does not wait for other services of the app, such as a map save.

The lock is in `OpenCrBaseHardware`, under every node: `write`, `write_arm`, `reboot_arm` and the three `set_*_torque` functions pass it before the board (`send_wheels`, `send_arm`, …). A device of your own implements the `send_*` functions. `tests/test_e_stop.cpp` fails when a function that reaches the board is added without a decision about the E-STOP.

**It is software.** It needs the app and the USB link to work, and it is off again after a restart of the app. The board keeps what it was told: when the app restarts during an E-STOP, the wheels and the arm stay without torque until you press the E-STOP and reset it once. So an app must not switch the torque on when it starts: the board does that itself when it is switched on. When the robot does not answer, use the power switch of the board. Without commands the firmware stops the wheels after 0.5 s and lets the arm hold its present pose after 1.5 s.

## Getting started

Copy the blocks in order. Each one was run as written on macOS and on clean Ubuntu 24.04 and 26.04 machines — no OpenCR board needed.

### 1. Prerequisites

CMake 3.25 or newer, a C++20 compiler, git, zlib, zstd and libsodium (for srf-engine). The driver itself uses only POSIX serial calls; flashing the board firmware has its own tools ([firmware/README.md](firmware/README.md)).

**macOS** — the Xcode Command Line Tools (compiler, git, zlib) and [Homebrew](https://brew.sh) for CMake:

```bash
xcode-select --install
brew install cmake zstd libsodium
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev libsodium-dev
```

Tested with Apple Clang 21 (Xcode 27) + CMake 3.28 on macOS, GCC 13 + CMake 3.28 (Ubuntu 24.04) and GCC 15 + CMake 4.2 (Ubuntu 26.04).

### 2. Get the source

```bash
git clone https://github.com/dooboostore-robotics/opencr-srf.git && cd opencr-srf
```

### 3. Configure

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

The driver needs [srf-engine](https://github.com/dooboostore-robotics/srf-engine) and [srf-control](https://github.com/dooboostore-robotics/srf-control). Checkouts next to this repo (`../srf-engine`, `../srf-control`, or `-DSRF_ENGINE_DIR=/path` · `-DSRF_CONTROL_DIR=/path`) are used; otherwise the first configure downloads them from GitHub (`-DSRF_ENGINE_GIT_TAG=main`), so it needs network access. For faster builds add `-G Ninja` (`brew install ninja` / `sudo apt install ninja-build`).

### 4. Build

```bash
cmake --build build -j 4
```

### 5. Test

```bash
ctest --test-dir build --output-on-failure
```

You should see `100% tests passed, 0 tests failed out of 1` (`opencr_srf_tests`: the firmware line protocol, gyro-bias tracking, the stale arm command filter, the serial link, `OpenCrNode` and `TorqueNode`).

### 6. Try it

```bash
SRF_TEST_FILTER=pty ./build/opencr_srf_tests
```

This drives the real serial code (`OpenCrHardware`) against a pseudo-terminal that plays the board: it connects, parses a status line (wheel positions, battery) and an IMU line, sends a wheel command, disconnects and reconnects. You should see `[ OK ] opencr_serial_pty_roundtrip` and `all tests passed (1 ran)`. On the real robot, flash the [firmware](firmware/README.md), set up the [udev rule](#stable-device-name-udev) and create the node with `OpenCrHardware` as shown in [Use it in your srf project](#use-it-in-your-srf-project).

### 7. Use it in your project

With CMake's FetchContent — nothing to clone by hand (srf-engine and srf-control come along unless your project already has `srf_engine::srf_engine` and `srf_control::srf_control`):

```cmake
cmake_minimum_required(VERSION 3.25)
project(my_robot LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)

include(FetchContent)
FetchContent_Declare(opencr_srf GIT_REPOSITORY https://github.com/dooboostore-robotics/opencr-srf.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(opencr_srf)

add_executable(my_robot main.cpp)
target_link_libraries(my_robot PRIVATE opencr_srf::opencr_srf)
```

Or as git submodules under `libs/` (what [srf-examples](https://github.com/dooboostore-robotics/srf-examples) does), engine first:

```bash
git submodule add https://github.com/dooboostore-robotics/srf-engine.git libs/srf-engine
git submodule add https://github.com/dooboostore-robotics/srf-control.git libs/srf-control
git submodule add https://github.com/dooboostore-robotics/opencr-srf.git libs/opencr-srf
```

```cmake
add_subdirectory(libs/srf-engine)
add_subdirectory(libs/srf-control)
add_subdirectory(libs/opencr-srf)
target_link_libraries(my_robot PRIVATE opencr_srf::opencr_srf)
```

`GIT_TAG main` follows the latest commit; pin a commit hash for reproducible builds. The code to create the node is in the next section.

### 8. Troubleshooting

- **`CMake 3.25 or higher is required`** — your CMake is too old (Ubuntu 22.04 ships 3.22). Install a newer one from [Kitware's APT repository](https://apt.kitware.com/) or with `pip install cmake`.
- **The first configure hangs or fails at `srf_engine`** — it is cloning srf-engine from GitHub. Check the network/proxy, or clone it yourself next to this repo (`git clone https://github.com/dooboostore-robotics/srf-engine.git ../srf-engine`) and configure again.
- **`Permission denied` opening `/dev/ttyACM0` on Linux** — add yourself to the `dialout` group (`sudo usermod -aG dialout $USER`, then log in again) or install the [udev rule](#stable-device-name-udev).
- **Connected but nothing moves** — the board still runs the stock ROBOTIS firmware, which speaks a different protocol: flash the one in [firmware/](firmware/README.md). The node's `diagnostics` status (`srf topic echo diagnostics`) shows bad lines and the last error.
- **Strange errors after switching compilers or CMake versions** — configure into a new build directory or delete `build/`.
- **The machine slows to a crawl or the compiler gets killed during the build** — with the default Makefile generator, `-j` without a number starts every compile job at once, which is why the build commands here say `-j 4`. Raise the number if you have more cores and RAM (about 1 GB per job), or configure with `-G Ninja`, which picks a sensible number by itself.

## Use it in your srf project

Add the library to your build as in [Getting started › 7](#7-use-it-in-your-project), then create the node:

```cpp
#include "opencr_srf/nodes/opencr_node.hpp"
#include "opencr_srf/opencr_hardware.hpp"
#include "srf_control/control_manager.hpp"
#include "srf_engine/sensor/sensor_manager.hpp"

constexpr double kWheelRadius = 0.033, kWheelSeparation = 0.287;   // TurtleBot3 Waffle Pi
srf_control::ControlManager controls(context);   // the read / write loop: create it before the node
opencr_srf::OpenCrNode opencr(context, controls,
    std::make_unique<opencr_srf::OpenCrHardware>(kWheelRadius, kWheelSeparation, "/dev/opencr"));
// controllers (srf_control::ControllerManagerNode) claim opencr.control()'s interfaces; then run the loops once:
context.sensors().start();
controls.start();
// when done: controls.stop() first, then context.sensors().stop()
```

| Node parameter | Default |
|---|---|
| `wheel_radius` / `wheel_separation` | `0.033` / `0.287` m (read-only: must match the serial device, set at start) |
| `control_read_period` / `control_write_period` | `0.02` / `0.02` s |
| `imu_topic` / `imu_frame` / `imu_period` | `imu` / `imu_link` / `0.02` s (topic and frame read-only) |
| `diagnostics_period` / `data_timeout` | `1.0` / `2.0` s |
| `diagnostics_name` / `hardware_id` | `OpenCR` / `""` (= port) |
| `enable_imu` | `true` (publish the IMU; changeable at run time) |

The node publishes the board's health on `diagnostics` once a second: connected, port, bad lines, errors, last error, status age, battery, wheel temperatures and currents, uptime. The errors here are those of the wheels and of sending; arm motor errors are in `arm_status().error`. Without an arm `bad lines` grows by one every 5 s: the firmware then reports its search for the arm in a line the driver does not read.

`OpenCrHardware(wheel_radius, wheel_separation, port, baud, command_period, command_timeout, left_dir, right_dir, max_wheel)`:

| Argument | Default | Meaning |
|---|---|---|
| `port` | — | Serial port, usually `/dev/opencr` (see udev below). |
| `baud` | `115200` | |
| `command_period` | `0.02` | How often `tick()` sends the wheel command [s]. |
| `command_timeout` | `0.5` | No `write()` for this long → wheels stop (on top of the firmware's own 0.5 s watchdog). Only for code that calls `write()` and `tick()` itself: under `OpenCrNode` the control loop writes in every cycle. |
| `left_dir`, `right_dir` | `1.0` | Wheel direction signs; flip if a wheel is mounted the other way. |
| `max_wheel` | `8.0` | Wheel speed clamp [rad/s]. |

## Stable device name (udev)

```bash
sudo cp udev/99-opencr.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger   # → /dev/opencr
```

## Viewer plugins

![OpenCR panel of the web viewer: battery voltage, wheel temperature and current, link state, uptime and the Beep button](docs/images/opencr-panel.png)

*The web panel with the simulated board: battery, temperatures and currents are made-up values from the simulator.*

Optional panels for the [srf-viz](https://github.com/dooboostore-robotics/srf-viz) viewers — Qt, terminal and web — showing the board's `diagnostics` status (from `OpenCrNode`): level and message, **battery voltage (≈ % for a 3S pack), wheel temperatures and currents, last error**, link counters, uptime. "no data" when nothing arrived for 3 s. The Qt and web panels also have a **Beep** button that calls the robot's `buzzer` service (`opencr_srf::BuzzerRequest`, `opencr_srf/buzzer.hpp`; in the web viewer through `host.beep` → the gateway's `buzzer` RPC) — it does nothing if the robot app offers no such service. Apart from Beep they only read topics, and never touch the device, so they work from a viewer on another machine.

| Viewer | Library (`viz/`) | Register in the viewer's main | Plugin id |
|---|---|---|---|
| Qt | `opencr_srf::viz_qt` (`viz/qt/opencr_srf_qt_plugin.hpp`) | `opencr_srf::viz::register_qt_plugin(registry);` | `opencr` (dock "OpenCR") |
| Terminal | `opencr_srf::viz_tui` (`viz/tui/opencr_plugin.hpp`) | `registry.add("opencr", [] { return std::make_unique<opencr_srf::viz::OpenCrTuiPlugin>(); });` | `opencr` (main menu, key `c` → "OpenCR (board · battery)" screen) |
| Web | `opencr_srf::viz_web` (`viz/web/opencr_srf_web_plugin.hpp`) | `opencr_srf::viz::register_web_plugin(registry);` | `opencr` (panel "OpenCR") |

Each `register_*_plugin` takes an optional status name — the node's `diagnostics_name`, default `"OpenCR"`. The web plugin is a `srf_viz::web::VizWebPlugin`: its `configure()` adds this repo's `artifacts/viz/web` (holding `opencr_srf.js`, built from `viz/web/front/*.ts`) to the gateway's static folders and relays `imu`, so the app needs no copy of the JS.

Each library is built only where its srf-viz target exists (`srf_viz::qt`, `srf_viz::tui`, `srf_viz::web`). The viewer apps are built inside the srf-viz build, which does not add this driver, so an app viewer adds `viz/` itself — adding it more than once is safe:

```cmake
add_subdirectory(<path>/opencr-srf/viz ${CMAKE_CURRENT_BINARY_DIR}/opencr_srf_viz)
target_link_libraries(my_viz_web PRIVATE opencr_srf::viz_web)   # or opencr_srf::viz_qt · opencr_srf::viz_tui
```

This repo's own `CMakeLists.txt` also ends with `add_subdirectory(viz)`, which builds the plugins when srf-viz was added before the driver. Example: srf-examples' `recycling-ws/viz/web`, `default-ws/viz/web` and `default-ws/viz/qt`.

## Simulator

Implement `opencr_srf::OpenCrBaseHardware` on top of your physics engine and hand a reference to the same `OpenCrNode` (`OpenCrNode node(context, controls, my_sim_board);` — borrowed, not owned). Controllers, odometry and everything above see the same interfaces as on the real robot.

`simulator/` has such a board for [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator): `opencr_srf::simulator::SimulatedOpenCrHardware` (`opencr_srf/simulator/simulated_opencr_hardware.hpp`), a simulator plugin that uses the robot's `DriveMount` and, when there is one, its `ArmMount`. It adds the encoder steps, IMU noise and bias, and motor currents.

```cmake
add_subdirectory(<path>/opencr-srf/simulator ${CMAKE_CURRENT_BINARY_DIR}/opencr_srf_simulator)  # after srf-simulator
target_link_libraries(my_simulator PRIVATE opencr_srf::simulator)   # + opencr_srf::simulator_audio (Qt 6 Multimedia) to hear the buzzer
```

| `SimulatedOpenCrOptions` | Default | Meaning |
|---|---|---|
| `noisy` | `true` | `false`: no noise |
| `seed` | `42` | Seed of the noise |
| `buzzer` | empty | Called when the buzzer sounds, e.g. `SimulatedBuzzer::play`; empty: only printed |

## Measured

Not measured yet on a robot: CPU load, the delay from a command to the wheels, IMU noise, odometry accuracy, the time to come back after an unplug.

## Layout

```
include/opencr_srf/  nodes/opencr_node.hpp  nodes/torque_node.hpp  buzzer.hpp  opencr_base_hardware.hpp  opencr_protocol.hpp  opencr_hardware.hpp  opencr_control.hpp  opencr_imu_sensor.hpp
src/                 nodes/opencr_node.cpp  nodes/torque_node.cpp  opencr_protocol.cpp  opencr_hardware.cpp  opencr_control.cpp  opencr_imu_sensor.cpp
tests/               test_opencr.cpp  test_opencr_hardware.cpp  test_opencr_node.cpp
firmware/            turtlebot_opencr/ (Arduino sketch) + setup/compile/upload scripts
udev/                99-opencr.rules
docs/                architecture.md  messages.md
simulator/                 simulated OpenCR and buzzer for srf-simulator — see "Simulator"
viz/                 viewer plugins: core/ (shared) qt/ tui/ web/ tests/ — see "Viewer plugins"
```

## License

MIT — see [LICENSE](LICENSE).
