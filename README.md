# opencr-srf

ROBOTIS **OpenCR 1.0** board driver for [srf](https://github.com/dooboostore-robotics/srf), the ROS 2–style C++ robotics framework, together with the board firmware it talks to.

Built for a TurtleBot3 (Waffle Pi) base with an OpenMANIPULATOR-X arm: two DYNAMIXEL wheels, a 4-joint arm with a gripper, the on-board IMU and buzzer.

| Layer | Class | What it does |
|---|---|---|
| **Node** | `opencr_srf::OpenCrNode` | **The one thing to create.** Starts the board link, registers the hardware interface with `context.controls()` and the IMU with `context.sensors()`; unregisters on destruction. Configured through srf parameters. |
| Device | `opencr_srf::OpenCrSerial` | USB serial link to the firmware: wheel speeds by inverse kinematics, arm targets, torque, reboot, buzzer; a reader thread parses state, IMU and errors; reconnects on unplug. |
| Device interface | `opencr_srf::OpenCrDevice` | What the nodes talk to. Implement it to plug in a simulator stand-in. |
| Line protocol | `opencr_protocol.hpp` | Pure parse/format helpers for the firmware's text lines, gyro-bias tracking, stale arm command filter. Unit-tested. |
| Control node | `opencr_srf::OpenCrControl` | An `srf::control::Control` (ros2_control-style hardware interface) exposing the joint state and command interfaces below. |
| Sensor node | `opencr_srf::OpenCrImu` | An `srf::sensor::Sensor` that publishes `srf::msgs::Imu`. |
| Firmware | `firmware/` | The Arduino sketch for the OpenCR board and its build/upload scripts — see [firmware/README.md](firmware/README.md). |

## Interfaces and topics

`OpenCrControl` exports (names follow the TurtleBot3 manipulation URDF):

| Joint | State interfaces | Command interface |
|---|---|---|
| `wheel_left_joint`, `wheel_right_joint` | `position`, `velocity` | `velocity` [rad/s] |
| `joint1` … `joint4`, `gripper_left_joint` | `position`, `velocity`, `effort` (motor current, A) | `position` [rad, gripper m] |
| `gripper_right_joint` | `position` (mirrors the left finger) | — |

Arm commands start as NaN, so the arm holds its pose until a controller writes a real target.

| Topic (default) | Type | Frame | Rate |
|---|---|---|---|
| `imu` | `Imu` | `imu_link` | as fast as the board sends it (~20 Hz) |

## Quick start

One command line — srf-engine is fetched automatically on the first configure if it is not next to this repo:

```bash
git clone https://github.com/dooboostore-robotics/opencr-srf.git && cd opencr-srf
cmake -S . -B build && cmake --build build -j && ctest --test-dir build
```

## Requirements

- C++20, CMake ≥ 3.25, Linux or macOS (POSIX serial)
- [srf-engine](https://github.com/dooboostore-robotics/srf-engine) (`srf::core`; serial helpers in `srf/hardware/serial.hpp`)
- The firmware in [firmware/](firmware/) flashed on the board — the stock ROBOTIS firmware speaks a different protocol.

## Use it in your srf project

With CMake's FetchContent — nothing to clone by hand (srf-engine comes along unless your project already has `srf::core`):

```cmake
include(FetchContent)
FetchContent_Declare(opencr_srf GIT_REPOSITORY https://github.com/dooboostore-robotics/opencr-srf.git GIT_TAG main)
FetchContent_MakeAvailable(opencr_srf)
target_link_libraries(my_robot PRIVATE opencr_srf::opencr_srf)
```

Or as a git submodule next to srf-engine (what [srf-examples](https://github.com/dooboostore-robotics/srf-examples) does):

```bash
git submodule add https://github.com/dooboostore-robotics/opencr-srf.git opencr-srf
```

```cmake
add_subdirectory(../srf-engine srf_engine_build)
add_subdirectory(../opencr-srf opencr_srf_build)
target_link_libraries(my_robot PRIVATE opencr_srf::opencr_srf)
```

```cpp
#include "opencr_srf/opencr_node.hpp"
#include "opencr_srf/opencr_serial.hpp"

constexpr double kWheelRadius = 0.033, kWheelSeparation = 0.287;   // TurtleBot3 Waffle Pi
opencr_srf::OpenCrNode opencr(context,
    std::make_unique<opencr_srf::OpenCrSerial>(kWheelRadius, kWheelSeparation, "/dev/opencr"));
// controllers (srf::control::ControllerManager) claim opencr.control()'s interfaces; then run the loops once:
context.sensors().start();
context.controls().start();
```

| Node parameter | Default |
|---|---|
| `wheel_radius` / `wheel_separation` | `0.033` / `0.287` m |
| `control_read_period` / `control_write_period` | `0.02` / `0.02` s |
| `imu_topic` / `imu_frame` / `imu_period` | `imu` / `imu_link` / `0.02` s |
| `diagnostics_period` / `data_timeout` | `1.0` / `2.0` s |
| `diagnostics_name` / `hardware_id` | `OpenCR` / `""` (= port) |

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

Optional panels for the [srf-viz](https://github.com/dooboostore-robotics/srf-viz) viewers — Qt, terminal and web — showing the board's `diagnostics` status (from `OpenCrNode`): level and message, **battery voltage (≈ % for a 3S pack), wheel temperatures and currents, last error**, link counters, uptime. "no data" when nothing arrived for 3 s. The Qt and web panels also have a **Beep** button that calls the robot's `buzzer` service (`srf::msgs::BuzzerRequest`; in the web viewer through `host.beep` → the gateway's `buzzer` RPC) — it does nothing if the robot app offers no such service. They only read topics, never the device, so they work from a viewer on another machine.

| Viewer | Library (`viz/`) | Register in the viewer's main | Plugin id |
|---|---|---|---|
| Qt | `opencr_srf::viz_qt` (`viz/qt/opencr_srf_qt_plugin.hpp`) | `opencr_srf::viz::register_qt_plugin(registry);` | `opencr` (dock "OpenCR") |
| Terminal | `opencr_srf::viz_tui` (`viz/tui/opencr_srf_tui_plugin.hpp`) | `opencr_srf::viz::register_tui_plugin(registry);` | `opencr` (tab "OpenCR") |
| Web | `opencr_srf::viz_web` (`viz/web/opencr_srf_web_plugin.hpp`) | `opencr_srf::viz::register_web_plugin(registry);` | `opencr` (panel "OpenCR") |

Each `register_*_plugin` takes an optional status name — the node's `diagnostics_name`, default `"OpenCR"`. The web plugin is a `srf::viz_web::VizWebPlugin`: its `configure()` adds this repo's `viz/web/www` (holding `plugins/opencr.js`) to the gateway's static folders, so the app needs no copy of the JS.

Each library is built only where its srf-viz target exists (`srf::viz`, `srf::viz_tui`, `srf::viz_web`). The viewer apps are built inside the srf-viz build, which does not add this driver, so an app viewer adds `viz/` itself — adding it more than once is safe:

```cmake
add_subdirectory(<path>/opencr-srf/viz ${CMAKE_CURRENT_BINARY_DIR}/opencr_srf_viz)
target_link_libraries(my_viz_web PRIVATE opencr_srf::viz_web)   # or opencr_srf::viz_qt · opencr_srf::viz_tui
```

This repo's own `CMakeLists.txt` also ends with `add_subdirectory(viz)`, which builds the plugins when srf-viz was added before the driver. Example: srf-examples' `recycling-ws/viz/web`, `default-ws/viz/web` and `default-ws/viz/qt`.

## Simulator

Implement `opencr_srf::OpenCrDevice` on top of your physics engine and hand a reference to the same `OpenCrNode` (`OpenCrNode node(context, my_sim_board);` — borrowed, not owned). Controllers, odometry and everything above see the same interfaces as on the real robot.

## Build and test on its own

```bash
cmake -S . -B build          # srf-engine: next to this repo, -DSRF_ENGINE_DIR=/path, or fetched from GitHub (-DSRF_ENGINE_GIT_TAG=main)
cmake --build build -j
ctest --test-dir build
```

## Layout

```
include/opencr_srf/  opencr_node.hpp  opencr_device.hpp  opencr_protocol.hpp  opencr_serial.hpp  opencr_control.hpp  opencr_imu.hpp
src/                 opencr_node.cpp  opencr_protocol.cpp  opencr_serial.cpp  opencr_control.cpp  opencr_imu.cpp
tests/               test_opencr.cpp  test_opencr_serial.cpp
firmware/            turtlebot_opencr/ (Arduino sketch) + setup/compile/upload scripts
udev/                99-opencr.rules
viz/                 viewer plugins: qt/ tui/ web/ (+ web/www/plugins/opencr.js) — see "Viewer plugins"
```

## License

MIT — see [LICENSE](LICENSE).
