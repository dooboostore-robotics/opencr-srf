English · [한국어](README_KO.md)

# opencr-srf

ROBOTIS **OpenCR 1.0** board driver for [srf](https://github.com/dooboostore-robotics/srf), the ROS 2–style C++ robotics framework, together with the board firmware it talks to.

Built for a TurtleBot3 (Waffle Pi) base with an OpenMANIPULATOR-X arm: two DYNAMIXEL wheels, a 4-joint arm with a gripper, the on-board IMU and buzzer.

| Layer | Class | What it does |
|---|---|---|
| **Node** | `opencr_srf::OpenCrNode` | **The one thing to create.** Starts the board link, registers the hardware interface with the app's `srf_control::ControlManager` ([srf-control](https://github.com/dooboostore-robotics/srf-control)) and the IMU with `context.sensors()`; unregisters on destruction. Configured through srf parameters. |
| Device | `opencr_srf::OpenCrSerial` | USB serial link to the firmware: wheel speeds by inverse kinematics, arm targets, torque, reboot, buzzer; a reader thread parses state, IMU and errors; reconnects on unplug. |
| Device interface | `opencr_srf::OpenCrDevice` | What the nodes talk to. Implement it to plug in a simulator stand-in. |
| Line protocol | `opencr_protocol.hpp` | Pure parse/format helpers for the firmware's text lines, gyro-bias tracking, stale arm command filter. Unit-tested. |
| Control node | `opencr_srf::OpenCrControl` | An `srf_control::Control` (ros2_control-style hardware interface) exposing the joint state and command interfaces below. |
| Sensor node | `opencr_srf::OpenCrImu` | An `srf_engine::sensor::Sensor` that publishes `srf_engine::msgs::Imu`. |
| Firmware | `firmware/` | The Arduino sketch for the OpenCR board and its build/upload scripts — see [firmware/README.md](firmware/README.md). |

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

After a reopened link the state is therefore unknown until torque is sent again.

`opencr_srf::TorqueNode(context, device)` (`opencr_srf/nodes/torque_node.hpp`) offers this to other nodes: services `arm/set_torque` and `wheel/set_torque` (`std_srvs/SetBool`), and `arm/torque_state` · `wheel/torque_state` (`std_msgs/String`: `on`, `off`, `unknown`) at 20 Hz. The state turns `unknown` when the board status is older than `data_timeout` (0.15 s), so it doubles as the board's heartbeat — [srf-teleop](https://github.com/dooboostore-robotics/srf-teleop)'s leader_follower listens to it.

| Topic (default) | Type | Frame | Rate |
|---|---|---|---|
| `imu` | `Imu` | `imu_link` | as fast as the board sends it (~20 Hz) |

## Getting started

Copy the blocks in order. Each one was run as written on macOS and on clean Ubuntu 24.04 and 26.04 machines — no OpenCR board needed.

### 1. Prerequisites

CMake 3.25 or newer, a C++20 compiler, git, zlib and zstd (for srf-engine). The driver itself uses only POSIX serial calls; flashing the board firmware has its own tools ([firmware/README.md](firmware/README.md)).

**macOS** — the Xcode Command Line Tools (compiler, git, zlib) and [Homebrew](https://brew.sh) for CMake:

```bash
xcode-select --install
brew install cmake zstd
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev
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

You should see `100% tests passed, 0 tests failed out of 1` (`opencr_srf_tests`: the firmware line protocol, gyro-bias tracking, the stale arm command filter and the serial link).

### 6. Try it

```bash
SRF_TEST_FILTER=pty ./build/opencr_srf_tests
```

This drives the real serial code (`OpenCrSerial`) against a pseudo-terminal that plays the board: it connects, parses a status line (wheel positions, battery) and an IMU line, sends a wheel command, disconnects and reconnects. You should see `[ OK ] opencr_serial_pty_roundtrip` and `all tests passed (1 ran)`. On the real robot, flash the [firmware](firmware/README.md), set up the [udev rule](#stable-device-name-udev) and create the node with `OpenCrSerial` as shown in [Use it in your srf project](#use-it-in-your-srf-project).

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
#include "opencr_srf/opencr_serial.hpp"
#include "srf_control/control_manager.hpp"
#include "srf_engine/sensor/sensor_manager.hpp"

constexpr double kWheelRadius = 0.033, kWheelSeparation = 0.287;   // TurtleBot3 Waffle Pi
srf_control::ControlManager controls(context);   // the read / write loop: create it before the node
opencr_srf::OpenCrNode opencr(context, controls,
    std::make_unique<opencr_srf::OpenCrSerial>(kWheelRadius, kWheelSeparation, "/dev/opencr"));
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

The node publishes the board's health on `diagnostics` once a second: connected, port, bad lines, errors, last error, status age, battery, wheel temperatures and currents, uptime.

`OpenCrSerial(wheel_radius, wheel_separation, port, baud, command_period, command_timeout, left_dir, right_dir, max_wheel)`:

| Argument | Default | Meaning |
|---|---|---|
| `port` | — | Serial port, usually `/dev/opencr` (see udev below). |
| `baud` | `115200` | |
| `command_period` | `0.02` | How often `tick()` sends the wheel command [s]. |
| `command_timeout` | `0.5` | No `write()` for this long → wheels stop (on top of the firmware's own 0.5 s watchdog). |
| `left_dir`, `right_dir` | `1.0` | Wheel direction signs; flip if a wheel is mounted the other way. |
| `max_wheel` | `8.0` | Wheel speed clamp [rad/s]. |

## Stable device name (udev)

```bash
sudo cp udev/99-opencr.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger   # → /dev/opencr
```

## Viewer plugins

Optional panels for the [srf-viz](https://github.com/dooboostore-robotics/srf-viz) viewers — Qt, terminal and web — showing the board's `diagnostics` status (from `OpenCrNode`): level and message, **battery voltage (≈ % for a 3S pack), wheel temperatures and currents, last error**, link counters, uptime. "no data" when nothing arrived for 3 s. The Qt and web panels also have a **Beep** button that calls the robot's `buzzer` service (`srf_engine::msgs::BuzzerRequest`; in the web viewer through `host.beep` → the gateway's `buzzer` RPC) — it does nothing if the robot app offers no such service. They only read topics, never the device, so they work from a viewer on another machine.

| Viewer | Library (`viz/`) | Register in the viewer's main | Plugin id |
|---|---|---|---|
| Qt | `opencr_srf::viz_qt` (`viz/qt/opencr_srf_qt_plugin.hpp`) | `opencr_srf::viz::register_qt_plugin(registry);` | `opencr` (dock "OpenCR") |
| Terminal | `opencr_srf::viz_tui` (`viz/tui/opencr_plugin.hpp`) | `registry.add("opencr", [] { return std::make_unique<opencr_srf::viz::OpenCrTuiPlugin>(); });` | `opencr` (main menu → "OpenCR" screen) |
| Web | `opencr_srf::viz_web` (`viz/web/opencr_srf_web_plugin.hpp`) | `opencr_srf::viz::register_web_plugin(registry);` | `opencr` (panel "OpenCR") |

Each `register_*_plugin` takes an optional status name — the node's `diagnostics_name`, default `"OpenCR"`. The web plugin is a `srf_viz::web::VizWebPlugin`: its `configure()` adds this repo's `viz/web/www` (holding `plugins/opencr.js`) to the gateway's static folders, so the app needs no copy of the JS.

Each library is built only where its srf-viz target exists (`srf_viz::qt`, `srf_viz::tui`, `srf_viz::web`). The viewer apps are built inside the srf-viz build, which does not add this driver, so an app viewer adds `viz/` itself — adding it more than once is safe:

```cmake
add_subdirectory(<path>/opencr-srf/viz ${CMAKE_CURRENT_BINARY_DIR}/opencr_srf_viz)
target_link_libraries(my_viz_web PRIVATE opencr_srf::viz_web)   # or opencr_srf::viz_qt · opencr_srf::viz_tui
```

This repo's own `CMakeLists.txt` also ends with `add_subdirectory(viz)`, which builds the plugins when srf-viz was added before the driver. Example: srf-examples' `recycling-ws/viz/web`, `default-ws/viz/web` and `default-ws/viz/qt`.

## Simulator

Implement `opencr_srf::OpenCrDevice` on top of your physics engine and hand a reference to the same `OpenCrNode` (`OpenCrNode node(context, controls, my_sim_board);` — borrowed, not owned). Controllers, odometry and everything above see the same interfaces as on the real robot.

## Layout

```
include/opencr_srf/  nodes/opencr_node.hpp  buzzer.hpp  opencr_device.hpp  opencr_protocol.hpp  opencr_serial.hpp  opencr_control.hpp  opencr_imu.hpp
src/                 nodes/opencr_node.cpp  opencr_protocol.cpp  opencr_serial.cpp  opencr_control.cpp  opencr_imu.cpp
tests/               test_opencr.cpp  test_opencr_serial.cpp  test_opencr_node.cpp
firmware/            turtlebot_opencr/ (Arduino sketch) + setup/compile/upload scripts
udev/                99-opencr.rules
viz/                 viewer plugins: qt/ tui/ web/ (+ web/www/plugins/opencr.js) — see "Viewer plugins"
```

## License

MIT — see [LICENSE](LICENSE).
