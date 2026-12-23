[English](README.md) · 한국어

# opencr-srf

ROS 2 스타일의 C++ 로보틱스 프레임워크 [srf](https://github.com/dooboostore-robotics/srf) 용 ROBOTIS **OpenCR 1.0** 보드 드라이버와, 이 드라이버가 통신하는 보드 펌웨어입니다.

OpenMANIPULATOR-X 팔을 얹은 TurtleBot3 (Waffle Pi) 베이스를 대상으로 만들었습니다: DYNAMIXEL 바퀴 두 개, 그리퍼가 달린 4관절 팔, 보드에 내장된 IMU 와 부저.

| 계층 | 클래스 | 하는 일 |
|---|---|---|
| **Node** | `opencr_srf::OpenCrNode` | **직접 만드는 건 이것 하나뿐입니다.** 보드 연결을 시작하고, hardware interface 를 앱의 `srf_control::ControlManager` ([srf-control](https://github.com/dooboostore-robotics/srf-control)) 에, IMU 를 `context.sensors()` 에 등록하며, 소멸될 때 등록을 해제합니다. srf parameter 로 설정합니다. |
| Device | `opencr_srf::OpenCrSerial` | 펌웨어와의 USB 시리얼 연결: 역기구학으로 계산한 바퀴 속도, 팔 목표값, 토크, 재부팅, 부저. 읽기 스레드가 상태·IMU·오류를 파싱하고, 케이블이 빠지면 다시 연결합니다. |
| Device interface | `opencr_srf::OpenCrDevice` | node 들이 대화하는 상대입니다. 이걸 구현하면 시뮬레이터 대역을 끼울 수 있습니다. |
| 라인 프로토콜 | `opencr_protocol.hpp` | 펌웨어 텍스트 라인을 파싱·포맷하는 순수 함수, 자이로 바이어스 추적, 오래된 팔 명령 필터. 단위 테스트가 있습니다. |
| Control node | `opencr_srf::OpenCrControl` | 아래의 joint state·command interface 를 내보내는 `srf_control::Control` (ros2_control 스타일 hardware interface). |
| Sensor node | `opencr_srf::OpenCrImu` | `srf_engine::msgs::Imu` 를 publish 하는 `srf_engine::sensor::Sensor`. |
| 펌웨어 | `firmware/` | OpenCR 보드용 Arduino 스케치와 빌드/업로드 스크립트 — [firmware/README.md](firmware/README.md) 참고. |

## 인터페이스와 topic

`OpenCrControl` 이 내보내는 인터페이스 (이름은 TurtleBot3 manipulation URDF 를 따릅니다):

| Joint | State interface | Command interface |
|---|---|---|
| `wheel_left_joint`, `wheel_right_joint` | `position`, `velocity` | `velocity` [rad/s] |
| `joint1` … `joint4`, `gripper_left_joint` | `position`, `velocity`, `effort` (모터 전류, A) | `position` [rad, 그리퍼는 m] |
| `gripper_right_joint` | `position` (왼쪽 손가락을 그대로 따라감) | — |

팔 명령은 NaN 으로 시작하므로, controller 가 실제 목표값을 쓰기 전까지 팔은 현재 자세를 유지합니다.

**토크** 는 interface 가 아니라 장치에서 켜고 끕니다: `set_arm_torque(bool)`, `set_arm_torque_joints(...)`, `set_wheel_torque(bool)`. 끄면 관절을 손으로 움직일 수 있습니다 (팔은 떨어지니 잡고 있어야 합니다). `arm_torque()` 와 `wheel_torque()` 는 이 연결에서 마지막으로 보낸 값을 돌려주고, 모르면 `nullopt` 입니다. 펌웨어가 토크를 알려 주지 않으므로 잰 값이 아닙니다.

| 일어난 일 | 바퀴 | 팔 |
|---|---|---|
| 토크가 꺼진 동안 명령이 계속 온다 | 꺼진 채 (`C` 는 속도 목표만 쓴다) | 꺼진 채 (`A` 는 꺼진 관절을 건너뛴다) |
| 보드가 켜지거나 다시 시작한다 | **켜진다** | **켜진다**, 그때 자세를 유지한다 |
| 재시작 없이 USB 만 다시 이어진다 | 그대로 | 그대로 |
| 모터 재부팅 | `R` 은 마지막 `T` 상태를 지킨다 | `AR` 은 재부팅한 관절을 **켠다** |

그래서 다시 이어진 뒤에는 토크를 다시 보내기 전까지 상태를 모릅니다.

다른 노드에게는 `opencr_srf::TorqueNode(context, device)` (`opencr_srf/nodes/torque_node.hpp`) 가 이것을 열어 줍니다: 서비스 `arm/set_torque` · `wheel/set_torque` (`std_srvs/SetBool`) 와 20 Hz 로 내는 `arm/torque_state` · `wheel/torque_state` (`std_msgs/String`: `on` · `off` · `unknown`). 보드 상태가 `data_timeout` (0.15 s) 보다 늙으면 `unknown` 이 되므로 보드의 심장 박동을 겸합니다 — [srf-teleop](https://github.com/dooboostore-robotics/srf-teleop) 의 leader_follower 가 듣습니다.

| Topic (기본값) | 타입 | Frame | 주기 |
|---|---|---|---|
| `imu` | `Imu` | `imu_link` | 보드가 보내는 만큼 (~20 Hz) |

## 시작하기

블록을 순서대로 복사해 실행하세요. 각 블록은 macOS 와 깨끗한 Ubuntu 24.04, 26.04 머신에서 적힌 그대로 실행해 확인했습니다 — OpenCR 보드는 없어도 됩니다.

### 1. 준비물

CMake 3.25 이상, C++20 컴파일러, git, zlib · zstd (srf-engine 용). 드라이버 자체는 POSIX 시리얼 호출만 씁니다. 보드 펌웨어를 굽는 데는 별도 도구가 필요합니다 ([firmware/README.md](firmware/README.md)).

**macOS** — Xcode Command Line Tools (컴파일러, git, zlib) 와 CMake 용 [Homebrew](https://brew.sh):

```bash
xcode-select --install
brew install cmake zstd
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev
```

macOS 에서는 Apple Clang 21 (Xcode 27) + CMake 3.28, Ubuntu 24.04 에서는 GCC 13 + CMake 3.28, Ubuntu 26.04 에서는 GCC 15 + CMake 4.2 로 테스트했습니다.

### 2. 소스 받기

```bash
git clone https://github.com/dooboostore-robotics/opencr-srf.git && cd opencr-srf
```

### 3. 구성 (configure)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

이 드라이버는 [srf-engine](https://github.com/dooboostore-robotics/srf-engine) 과 [srf-control](https://github.com/dooboostore-robotics/srf-control) 이 필요합니다. 이 저장소 옆에 체크아웃이 있으면 (`../srf-engine`, `../srf-control`, 또는 `-DSRF_ENGINE_DIR=/path` · `-DSRF_CONTROL_DIR=/path`) 그걸 쓰고, 없으면 첫 configure 때 GitHub 에서 받아오므로 (`-DSRF_ENGINE_GIT_TAG=main`) 네트워크 연결이 필요합니다. 빌드를 빠르게 하려면 `-G Ninja` 를 붙이세요 (`brew install ninja` / `sudo apt install ninja-build`).

### 4. 빌드

```bash
cmake --build build -j 4
```

### 5. 테스트

```bash
ctest --test-dir build --output-on-failure
```

`100% tests passed, 0 tests failed out of 1` 이 나와야 합니다 (`opencr_srf_tests`: 펌웨어 라인 프로토콜, 자이로 바이어스 추적, 오래된 팔 명령 필터, 시리얼 연결).

### 6. 실행해 보기

```bash
SRF_TEST_FILTER=pty ./build/opencr_srf_tests
```

실제 시리얼 코드(`OpenCrSerial`)를 보드 역할을 하는 의사 터미널(pseudo-terminal)에 연결해 돌립니다: 연결하고, 상태 라인(바퀴 위치, 배터리)과 IMU 라인을 파싱하고, 바퀴 명령을 보내고, 연결을 끊었다가 다시 연결합니다. `[ OK ] opencr_serial_pty_roundtrip` 과 `all tests passed (1 ran)` 이 나와야 합니다. 실제 로봇에서는 [펌웨어](firmware/README.md)를 굽고, [udev 규칙](#고정-장치-이름-udev)을 설정한 뒤, [srf 프로젝트에서 사용하기](#srf-프로젝트에서-사용하기)에 나온 대로 `OpenCrSerial` 로 node 를 만드세요.

### 7. 내 프로젝트에서 사용하기

CMake FetchContent 를 쓰면 손으로 clone 할 것이 없습니다 (프로젝트에 이미 `srf_engine::srf_engine` · `srf_control::srf_control` 이 없으면 srf-engine · srf-control 도 함께 받아옵니다):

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

또는 `libs/` 아래 git submodule 로 넣을 수도 있습니다 ([srf-examples](https://github.com/dooboostore-robotics/srf-examples) 가 쓰는 방식). engine 을 먼저 넣으세요:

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

`GIT_TAG main` 은 최신 커밋을 따라갑니다. 재현 가능한 빌드가 필요하면 커밋 해시로 고정하세요. node 를 만드는 코드는 다음 섹션에 있습니다.

### 8. 문제 해결

- **`CMake 3.25 or higher is required`** — CMake 가 너무 오래됐습니다 (Ubuntu 22.04 기본은 3.22). [Kitware APT 저장소](https://apt.kitware.com/)나 `pip install cmake` 로 새 버전을 설치하세요.
- **첫 configure 가 `srf_engine` 에서 멈추거나 실패함** — GitHub 에서 srf-engine 을 clone 하는 중입니다. 네트워크/프록시를 확인하거나, 이 저장소 옆에 직접 clone 한 뒤 (`git clone https://github.com/dooboostore-robotics/srf-engine.git ../srf-engine`) 다시 configure 하세요.
- **Linux 에서 `/dev/ttyACM0` 을 열 때 `Permission denied`** — 자신을 `dialout` 그룹에 추가하거나 (`sudo usermod -aG dialout $USER` 후 다시 로그인) [udev 규칙](#고정-장치-이름-udev)을 설치하세요.
- **연결은 됐는데 아무것도 안 움직임** — 보드에 아직 ROBOTIS 기본 펌웨어가 올라가 있는데, 이 펌웨어는 다른 프로토콜을 씁니다. [firmware/](firmware/README.md) 에 있는 펌웨어를 구우세요. node 의 `diagnostics` 상태(`srf topic echo diagnostics`)에서 잘못된 라인 수와 마지막 오류를 볼 수 있습니다.
- **컴파일러나 CMake 버전을 바꾼 뒤 이상한 오류가 남** — 새 빌드 디렉터리로 configure 하거나 `build/` 를 지우세요.
- **빌드 중 머신이 극도로 느려지거나 컴파일러가 강제 종료됨** — 기본 Makefile 생성기에서 숫자 없이 `-j` 를 쓰면 모든 컴파일 작업을 한꺼번에 시작합니다. 그래서 여기 빌드 명령은 `-j 4` 로 적혀 있습니다. 코어와 RAM 이 더 많으면 숫자를 올리거나 (작업당 약 1 GB), 알아서 적당한 수를 고르는 `-G Ninja` 로 configure 하세요.

## srf 프로젝트에서 사용하기

[시작하기 › 7](#7-내-프로젝트에서-사용하기) 처럼 라이브러리를 빌드에 추가한 뒤 node 를 만듭니다:

```cpp
#include "opencr_srf/nodes/opencr_node.hpp"
#include "opencr_srf/opencr_serial.hpp"
#include "srf_control/control_manager.hpp"
#include "srf_engine/sensor/sensor_manager.hpp"

constexpr double kWheelRadius = 0.033, kWheelSeparation = 0.287;   // TurtleBot3 Waffle Pi
srf_control::ControlManager controls(context);   // 읽기 · 쓰기 루프: node 보다 먼저 만든다
opencr_srf::OpenCrNode opencr(context, controls,
    std::make_unique<opencr_srf::OpenCrSerial>(kWheelRadius, kWheelSeparation, "/dev/opencr"));
// controller 들(srf_control::ControllerManagerNode)이 opencr.control() 의 interface 를 claim 한 뒤, 루프를 한 번 시작:
context.sensors().start();
controls.start();
// 끝낼 때: controls.stop() 을 먼저, 그다음 context.sensors().stop()
```

| Node parameter | 기본값 |
|---|---|
| `wheel_radius` / `wheel_separation` | `0.033` / `0.287` m (읽기 전용: 시리얼 장치 값과 같아야 해서 켤 때 정함) |
| `control_read_period` / `control_write_period` | `0.02` / `0.02` s |
| `imu_topic` / `imu_frame` / `imu_period` | `imu` / `imu_link` / `0.02` s (topic 과 frame 은 읽기 전용) |
| `diagnostics_period` / `data_timeout` | `1.0` / `2.0` s |
| `diagnostics_name` / `hardware_id` | `OpenCR` / `""` (= 포트) |
| `enable_imu` | `true` (IMU 를 낸다. 실행 중에 바꿀 수 있다) |

node 는 보드 상태를 1초마다 `diagnostics` 로 publish 합니다: 연결 여부, 포트, 잘못된 라인 수, 오류 수, 마지막 오류, 상태 경과 시간, 배터리, 바퀴 온도와 전류, 가동 시간.

`OpenCrSerial(wheel_radius, wheel_separation, port, baud, command_period, command_timeout, left_dir, right_dir, max_wheel)`:

| 인자 | 기본값 | 의미 |
|---|---|---|
| `port` | — | 시리얼 포트. 보통 `/dev/opencr` (아래 udev 참고). |
| `baud` | `115200` | |
| `command_period` | `0.02` | `tick()` 이 바퀴 명령을 보내는 간격 [s]. |
| `command_timeout` | `0.5` | 이 시간 동안 `write()` 가 없으면 바퀴를 멈춤 (펌웨어 자체의 0.5 s watchdog 과 별도로). |
| `left_dir`, `right_dir` | `1.0` | 바퀴 방향 부호. 바퀴가 반대로 달려 있으면 뒤집으세요. |
| `max_wheel` | `8.0` | 바퀴 속도 상한 [rad/s]. |

## 고정 장치 이름 (udev)

```bash
sudo cp udev/99-opencr.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger   # → /dev/opencr
```

## 뷰어 플러그인

[srf-viz](https://github.com/dooboostore-robotics/srf-viz) 뷰어(Qt, 터미널, 웹)용 선택 패널로, `OpenCrNode` 가 내는 보드의 `diagnostics` 상태를 보여 줍니다: 레벨과 메시지, **배터리 전압 (3S 팩 기준 ≈ %), 바퀴 온도와 전류, 마지막 오류**, 링크 카운터, 가동 시간. 3초 동안 아무것도 오지 않으면 "no data" 로 표시합니다. Qt 와 웹 패널에는 로봇의 `buzzer` service(`srf_engine::msgs::BuzzerRequest`)를 호출하는 **Beep** 버튼도 있습니다 (웹 뷰어에서는 `host.beep` → gateway 의 `buzzer` RPC 를 거침). 로봇 앱이 그런 service 를 제공하지 않으면 아무 일도 하지 않습니다. 패널은 topic 만 읽고 장치에는 손대지 않으므로, 다른 머신의 뷰어에서도 동작합니다.

| 뷰어 | 라이브러리 (`viz/`) | 뷰어 main 에서 등록 | Plugin id |
|---|---|---|---|
| Qt | `opencr_srf::viz_qt` (`viz/qt/opencr_srf_qt_plugin.hpp`) | `opencr_srf::viz::register_qt_plugin(registry);` | `opencr` (dock "OpenCR") |
| 터미널 | `opencr_srf::viz_tui` (`viz/tui/opencr_plugin.hpp`) | `registry.add("opencr", [] { return std::make_unique<opencr_srf::viz::OpenCrTuiPlugin>(); });` | `opencr` (메인 메뉴 → "OpenCR" 화면) |
| 웹 | `opencr_srf::viz_web` (`viz/web/opencr_srf_web_plugin.hpp`) | `opencr_srf::viz::register_web_plugin(registry);` | `opencr` (panel "OpenCR") |

각 `register_*_plugin` 은 상태 이름을 선택 인자로 받습니다 — node 의 `diagnostics_name` 이며 기본값은 `"OpenCR"` 입니다. 웹 플러그인은 `srf_viz::web::VizWebPlugin` 입니다: `configure()` 가 이 저장소의 `viz/web/www` (`plugins/opencr.js` 가 들어 있음)를 gateway 의 정적 폴더에 추가하므로, 앱에 JS 를 복사할 필요가 없습니다.

각 라이브러리는 해당 srf-viz target (`srf_viz::qt`, `srf_viz::tui`, `srf_viz::web`)이 있을 때만 빌드됩니다. 뷰어 앱은 srf-viz 빌드 안에서 빌드되는데 srf-viz 는 이 드라이버를 추가하지 않으므로, 앱 뷰어가 직접 `viz/` 를 추가합니다 — 여러 번 추가해도 안전합니다:

```cmake
add_subdirectory(<path>/opencr-srf/viz ${CMAKE_CURRENT_BINARY_DIR}/opencr_srf_viz)
target_link_libraries(my_viz_web PRIVATE opencr_srf::viz_web)   # 또는 opencr_srf::viz_qt · opencr_srf::viz_tui
```

이 저장소의 `CMakeLists.txt` 도 마지막에 `add_subdirectory(viz)` 가 있어서, srf-viz 가 드라이버보다 먼저 추가돼 있으면 플러그인을 빌드합니다. 예: srf-examples 의 `recycling-ws/viz/web`, `default-ws/viz/web`, `default-ws/viz/qt`.

## 시뮬레이터

물리 엔진 위에 `opencr_srf::OpenCrDevice` 를 구현하고, 그 참조를 같은 `OpenCrNode` 에 넘기세요 (`OpenCrNode node(context, controls, my_sim_board);` — 빌려 쓰는 것이지 소유하지 않음). controller, odometry 와 그 위의 모든 것이 실제 로봇과 똑같은 interface 를 보게 됩니다.

## 디렉터리 구조

```
include/opencr_srf/  nodes/opencr_node.hpp  buzzer.hpp  opencr_device.hpp  opencr_protocol.hpp  opencr_serial.hpp  opencr_control.hpp  opencr_imu.hpp
src/                 nodes/opencr_node.cpp  opencr_protocol.cpp  opencr_serial.cpp  opencr_control.cpp  opencr_imu.cpp
tests/               test_opencr.cpp  test_opencr_serial.cpp  test_opencr_node.cpp
firmware/            turtlebot_opencr/ (Arduino sketch) + setup/compile/upload scripts
udev/                99-opencr.rules
viz/                 viewer plugins: qt/ tui/ web/ (+ web/www/plugins/opencr.js) — see "Viewer plugins"
```

## 라이선스

MIT — [LICENSE](LICENSE) 참고.
