# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Fixed

- `EStopNode` no longer answers "E-STOP is off" when the hardware did not take the reset.
- `EStopNode`: an E-STOP that the device pressed itself gets a name of its own in `hardware/e_stop_press`, so a reset of an older press does not lift it.

### Added

- **Breaking:** the E-STOP takes all torque away (wheels, arm, gripper): the arm falls. Its reset gives the torque back at the pose of that moment, to what had it. With `1` (`EStop::HoldTorque`) it stops the robot and keeps the torque, as before. `hardware/e_stop_trigger` takes the number as a `std_msgs/String` (empty = `0`), and `hardware/e_stop_level` tells it. The peer protocol is the same, so build robots and viewers together: a viewer from before cannot press it (it says that there is no answer).
- `hardware/e_stop_signal` (`std_msgs/String`, the same number) presses it as a topic, for a button or a node that only sends.
- E-STOP for the whole robot: `EStopNode` (`hardware/e_stop_trigger`, `hardware/e_stop_reset`, `hardware/e_stop`, `hardware/e_stop_press`) and the lock in `OpenCrDevice` (`e_stop`, `e_stop_reset`, `e_stop_level` of `srf_engine::hardware::Hardware`) that every wheel and arm command passes. A reset is refused while a goal is still ending or something still commands a motion (`still commanded: arm_joint_command`). **Breaking** for your own devices: implement `send_wheels`, `send_arm`, `send_arm_reboot` and `send_*_torque` instead of `write`, `write_arm`, `reboot_arm` and `set_*_torque`; `reboot_arm` and `set_*_torque` now return whether it was sent.
- `TorqueNode` (`opencr_srf/nodes/torque_node.hpp`): services `arm/set_torque` · `wheel/set_torque` (`std_srvs/SetBool`) and the state topics `arm/torque_state` · `wheel/torque_state`. Moved here from srf-examples' physical-ai-ws; names and behaviour are unchanged.
- `OpenCrDevice::set_wheel_torque` (firmware `T,0` · `T,1`): switch the wheels off to push the robot by hand. `arm_torque()` · `wheel_torque()` tell the torque as last sent on this connection, or nothing when it is unknown. The simulated OpenCR now really switches the arm and wheel torque (it ignored `set_arm_torque`).
- `opencr_srf::viz::add_buzzer_service(rpc, context)`: the `buzzer` RPC behind the Beep button of the web panel. The viewer apps had each their own copy.
- Every topic can be switched off and on while the node runs (`enable_imu`, `enable_diagnostics`, `enable_rosout`, …; see srf-engine).

### Changed

- **Breaking**: the headers are in the folders that all drivers have: `opencr_base_hardware.hpp`, `opencr_hardware.hpp` are in `opencr_srf/hardware/`, `opencr_control.hpp` is in `opencr_srf/devices/control/`, `opencr_imu_sensor.hpp` is in `opencr_srf/devices/sensor/`. The stand-in of the simulator is in `opencr_srf/simulator/hardware/`. Classes are unchanged.
- The texts of the viewer plugins are in `configs/lang/` (were in `artifacts/lang/`). A plugin gives the folder to the viewer (`add_lang` of srf-viz), so they are read at start and not built in.
- `battery_percent(volts)` (`opencr_srf/battery_percent.hpp`) tells how full the battery is; the viewers use it. The battery of the simulated board sags by 0.2 V at full speed, not by 2 V.
- **Breaking**: `OpenCrNode` takes no `ControlManager`: it registers the wheels, the arm and the IMU with `context.devices()`. The library needs only srf-engine; srf-control is for the tests.
- **Breaking**: one pattern for the names of all drivers: `OpenCrDevice` → `OpenCrBaseHardware`, `OpenCrSerial` → `OpenCrHardware`, `OpenCrImu` → `OpenCrImuSensor`, `SimulatedOpenCr` → `SimulatedOpenCrHardware`, and their files likewise (`..._hardware`, `..._sensor`); the folder `sim/` is `simulator/` (`opencr_srf/simulator/`, target `opencr_srf::simulator`, namespace `simulator`).
- The web plugin is written in TypeScript with SWC (`viz/web/front/*.ts`) and built into one file, `artifacts/viz/web/opencr_srf.js`, served as `/opencr_srf.js` (was `/plugins/opencr.js`). It looks and works as before, and needs a srf-viz that serves `/swc.js`.
- The texts of the viewer plugins are in `artifacts/lang/`, one file per language, and shown in the language of the viewer (see "Texts in other languages" of srf-engine).
- `OpenCrNode` takes the app's `srf_control::ControlManager` as its second argument (`OpenCrNode(context, controls, device, …)`; it used `context.controls()`), and `OpenCrControl` is a `srf_control::Control`: hardware control moved from srf-engine to [srf-control](https://github.com/dooboostore-robotics/srf-control), a new dependency. Parameters, topics and interfaces are unchanged.
- Name remapping (`Context::Options::remappings` of srf-engine) also covers the topics the sensor publishes (`imu`).
- The node header ends in `_node` like its class: `opencr_srf/nodes/opencr.hpp` → `opencr_srf/nodes/opencr_node.hpp` (`OpenCrNode` unchanged).
- The web plugin relays `imu` (was in the srf-viz default relay list).
- Follows the renamed engine and viewer libraries: `srf_engine::` / `srf_engine::srf_engine`, viewer plugins on `srf_viz::qt`, `srf_viz::tui` and `srf_viz::web` (ROS-style: repo name = include folder = namespace = CMake target). Wire, topic, service and action names are unchanged.

### Fixed

- Qt: the buzzer button does not hold up the window while the robot does not answer.
- When the USB link is reopened, `OpenCrSerial` no longer sends the arm target from before the unplug: an arm that had sagged or was moved by hand jumped back to it. Each joint holds its pose until its command changes, as after a torque switch. `OpenCrControl::read()` returns `false` while the board is unplugged and until all four arm joints have reported their position, so an arm trajectory ends as canceled and the arm is not pulled to zero at start (see srf-control).

### Added

- One-step build: when srf-engine is not next to the repo, CMake fetches it from GitHub (`SRF_ENGINE_GIT_TAG`, default `main`); README "Quick start" and FetchContent usage.
- Viewer plugins for srf-viz (`viz/`): Qt `opencr_srf::viz_qt`, terminal `opencr_srf::viz_tui` and web `opencr_srf::viz_web` (`plugins/opencr.js`) — the driver's diagnostics status at a glance; built only where the srf-viz targets exist.
- `OpenCrNode` publishes the board's health on `diagnostics` (connected, port, errors, status age, battery, wheel temperatures/currents, uptime).

- `opencr_srf::OpenCrNode`: one node that starts the board link, registers the hardware interface with `context.controls()` and the IMU with `context.sensors()`, configured through srf parameters.
- Device: `OpenCrSerial` (USB serial link with a reader thread and reconnect on unplug) behind the `OpenCrDevice` interface, so a simulator stand-in can be plugged in.
- Pure line protocol helpers (`opencr_protocol.hpp`), gyro-bias tracking and a stale arm command filter.
- `OpenCrControl`: ros2_control-style hardware interface for the TurtleBot3 wheels and the OpenMANIPULATOR-X arm and gripper; `OpenCrImu`: IMU sensor node.
- OpenCR firmware (Arduino sketch) with build and upload scripts, and a udev rule.
- Tests (`opencr_srf_tests`): line parse/format and a serial round trip over a pseudo-terminal.
