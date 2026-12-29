[English](README.md) · 한국어

# opencr-srf

**바퀴도 팔도 자이로도 케이블 하나로.** ROBOTIS OpenCR 1.0 보드의 드라이버와, 그 보드에서 도는 펌웨어다. OpenMANIPULATOR-X 팔을 얹은 TurtleBot3 Waffle Pi에 맞췄다. [소개 페이지](https://dooboostore-robotics.github.io/package/opencr-srf).

![배터리 전압, 바퀴 온도와 전류, 연결 상태, 소리 버튼이 있는 패널](docs/images/front/hero.jpg)

*웹 뷰어로 본 보드: 배터리, 바퀴, 연결, 소리 내는 버튼. 시뮬레이션.*

| 노드 하나 | 케이블이 빠져도 | 시뮬레이터에서도 같은 코드 |
|---|---|---|
| `OpenCrNode`만 만들면 바퀴, 팔, 그리퍼, IMU, 부저를 쓸 수 있다. | 보드가 돌아오면 스스로 다시 붙는다. | 같은 인터페이스 뒤에서 시뮬레이션 보드가 진짜 보드를 대신한다. |

## 해 보기: 보드 없이

시험 프로그램이 가상 시리얼 포트로 보드 노릇을 한다. 상태를 읽고, 바퀴 명령을 보내고, 선을 끊었다가 다시 붙는다:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j 4
SRF_TEST_FILTER=pty ./build/opencr_srf_tests
```

```text
running 13 tests
[ OK ] opencr_serial_pty_roundtrip
all tests passed (1 ran)
```

먼저 깔 것은 [시작하기](#시작하기)에 있다. 진짜 보드가 있으면 [srf 프로젝트에서 사용하기](#srf-프로젝트에서-사용하기)로 간다.

## 무엇이 들어 있나

ROS 2 스타일의 C++ 로보틱스 프레임워크 [srf](https://github.com/dooboostore-robotics/srf) 용 ROBOTIS **OpenCR 1.0** 보드 드라이버와, 이 드라이버가 통신하는 보드 펌웨어다.

OpenMANIPULATOR-X 팔을 얹은 TurtleBot3 (Waffle Pi) 베이스를 대상으로 만들었다: DYNAMIXEL 바퀴 두 개, 그리퍼가 달린 4관절 팔, 보드에 내장된 IMU 와 부저.

| 계층 | 클래스 | 하는 일 |
|---|---|---|
| **노드** | `opencr_srf::OpenCrNode` | **직접 만드는 건 이것 하나뿐이다.** 보드 연결을 시작하고, 하드웨어 인터페이스를 앱의 `srf_control::ControlManager` ([srf-control](https://github.com/dooboostore-robotics/srf-control)) 에, IMU 를 `context.sensors()` 에 등록하며, 소멸될 때 등록을 해제한다. srf 파라미터로 설정한다. |
| 장치 | `opencr_srf::OpenCrHardware` | 펌웨어와의 USB 시리얼 연결: 역기구학으로 계산한 바퀴 속도, 팔 목표값, 토크, 재부팅, 부저. 읽기 스레드가 상태·IMU·오류를 파싱하고, 케이블이 빠지면 다시 연결한다. |
| 장치 인터페이스 | `opencr_srf::OpenCrBaseHardware` | 노드들이 대화하는 상대다. 이걸 구현하면 시뮬레이터 대역을 끼울 수 있다. |
| 라인 프로토콜 | `opencr_protocol.hpp` | 펌웨어 텍스트 라인을 파싱·포맷하는 순수 함수, 자이로 바이어스 추적, 오래된 팔 명령 필터. 단위 테스트가 있다. |
| 제어 노드 | `opencr_srf::OpenCrControl` | 아래의 관절 상태·명령 인터페이스를 내보내는 `srf_control::Control` (ros2_control 스타일 하드웨어 인터페이스). |
| 센서 노드 | `opencr_srf::OpenCrImuSensor` | `srf_engine::msgs::Imu` 를 내는 `srf_engine::sensor::Sensor`. |
| 펌웨어 | `firmware/` | OpenCR 보드용 Arduino 스케치와 빌드/업로드 스크립트 — [firmware/README.md](firmware/README_KO.md) 참고. |

## 흐름

```mermaid
flowchart LR
    CT["controller<br/>(srf-control)"] <-->|"명령 · 관절 상태"| N["OpenCrNode"]
    T["TorqueNode"] --> D
    N <--> D["OpenCrHardware"]
    D <-->|"USB, 텍스트 줄"| B["OpenCR<br/>firmware/"]
    B <--> M["바퀴 · 팔<br/>IMU · 부저"]
    S["시뮬레이터"] -.-> N
    N -->|"imu, diagnostics"| V["위치 추정<br/>뷰어"]
```

짜임 · 스레드 · 명령의 길 · 케이블이 빠졌을 때: [architecture](docs/architecture_KO.md). 시리얼 줄과 `buzzer` 서비스의 칸: [messages](docs/messages_KO.md).

## 인터페이스와 토픽

`OpenCrControl` 이 내보내는 인터페이스 (이름은 TurtleBot3 manipulation URDF 를 따른다):

| Joint | 상태 인터페이스 | 명령 인터페이스 |
|---|---|---|
| `wheel_left_joint`, `wheel_right_joint` | `position`, `velocity` | `velocity` [rad/s] |
| `joint1` … `joint4`, `gripper_left_joint` | `position`, `velocity`, `effort` (모터 전류, A) | `position` [rad, 그리퍼는 m] |
| `gripper_right_joint` | `position` (왼쪽 손가락을 그대로 따라감) | — |

팔 명령은 NaN 으로 시작하므로, controller 가 실제 목표값을 쓰기 전까지 팔은 현재 자세를 유지한다.

**토크** 는 인터페이스가 아니라 장치에서 켜고 끈다: `set_arm_torque(bool)`, `set_arm_torque_joints(...)`, `set_wheel_torque(bool)`. 끄면 관절을 손으로 움직일 수 있다 (팔은 떨어지니 잡고 있어야 한다). `arm_torque()` 와 `wheel_torque()` 는 이 연결에서 마지막으로 보낸 값을 돌려주고, 모르면 `nullopt` 이다. 펌웨어가 토크를 알려 주지 않으므로 잰 값이 아니다.

| 일어난 일 | 바퀴 | 팔 |
|---|---|---|
| 토크가 꺼진 동안 명령이 계속 온다 | 꺼진 채 (`C` 는 속도 목표만 쓴다) | 꺼진 채 (`A` 는 꺼진 관절을 건너뛴다) |
| 보드가 켜지거나 다시 시작한다 | **켜진다** | **켜진다**, 그때 자세를 유지한다 |
| 재시작 없이 USB 만 다시 이어진다 | 그대로 | 그대로 |
| 모터 재부팅 | `R` 은 마지막 `T` 상태를 지킨다 | `AR` 은 재부팅한 관절을 **켠다** |

그래서 다시 이어진 뒤에는 토크를 다시 보내기 전까지 상태를 모른다. 팔은 그때 자세를 유지한다: 옛 목표는 다시 보내지 않고, 관절마다 새 명령을 기다리며, 가던 팔 궤적은 취소로 끝난다. 그리퍼가 쥔 것은 놓칠 수 있다 (알려진 한계). 바퀴는 다음 `cmd_vel` 을 바로 따른다.

다른 노드에게는 `opencr_srf::TorqueNode(context, device)` (`opencr_srf/nodes/torque_node.hpp`) 가 이것을 열어 준다: 서비스 `arm/set_torque` · `wheel/set_torque` (`std_srvs/SetBool`) 와 20 Hz 로 내는 `arm/torque_state` · `wheel/torque_state` (`std_msgs/String`: `on` · `off` · `unknown`). 보드 상태가 `data_timeout` (0.15 s) 보다 늙으면 `unknown` 이 되므로 보드의 심장 박동을 겸한다 — [srf-teleop](https://github.com/dooboostore-robotics/srf-teleop) 의 leader_follower 가 듣는다.

| 토픽 (기본값) | 타입 | 프레임 | 주기 |
|---|---|---|---|
| `imu` | `Imu` | `imu_link` | 보드가 보내는 만큼 (~20 Hz) |
| `diagnostics` | `DiagnosticArray` | — | 1 Hz: 보드 상태, [아래](#srf-프로젝트에서-사용하기) 참고 |

## E-STOP

로봇 전체에 듣는 정지 하나다. 사람이 화면이나 따로 단 단추로 누른다. 로봇은 늘 풀린 채로 켜진다. 어디까지 멈출지는 숫자로 정한다:

| 보내는 값 | 코드에서 (`srf_engine::hardware::EStop`) | 화면의 단추 | 하는 일 |
|---|---|---|---|
| `0` 또는 빈 값 | `ReleaseTorque` (기본) | **E-STOP** | **토크가 모두 풀린다**: 팔은 떨어지고, 그리퍼는 쥔 것을 놓고, 바퀴는 그냥 구른다 |
| `1` | `HoldTorque` | **E-PAUSE** | 그 자리에서 멈춘다. **토크는 그대로다** |

다른 값은 모두 `0` 으로 친다. `1` 이 걸린 채 `0` 이 오면 `0` 으로 바뀐다. 거꾸로는 안 바뀐다: 토크가 돌아오지 않는다.

`opencr_srf::EStopNode(context, device)` (`opencr_srf/nodes/e_stop_node.hpp`) 를 `OpenCrNode` 옆에 만들면 생긴다. `e_stop(level)` · `e_stop_reset()` · `e_stop_level()` 을 구현한 `srf_engine::hardware::Hardware` 면 무엇에나 쓸 수 있다: 모터를 어떻게 멈출지는 장치가 정한다. [srf-viz](https://github.com/dooboostore-robotics/srf-viz) 화면의 App 고르는 창에 단추가 있다.

| 이름 | 타입 | 하는 일 |
|---|---|---|
| `hardware/e_stop_trigger` | `std_msgs/String` (숫자) → `std_srvs/Trigger` 의 답 | 누르고, 걸렸는지 답한다 |
| `hardware/e_stop_signal` | `std_msgs/String` (숫자) | 이것도 누른다. 보내기만 하는 단추나 노드를 위한 것이다. 답이 없으니 `hardware/e_stop` 을 본다. 토픽은 한 로봇에게 보내지 않으면 붙어 있는 로봇 모두에게 가고, 이 토픽이 든 녹화를 재생해도 걸린다 |
| `hardware/e_stop_reset` | `std_msgs/String` → `std_srvs/Trigger` 의 답 | 요청에 적힌 누름을 푼다 (`hardware/e_stop_press` 가 알린 것). 다른 누름이면 거절한다 |
| `hardware/e_stop_press` | `std_msgs/String`, latched, 0.5 초마다 | 마지막 누름의 이름. 걸린 채 또 눌러도 새 이름이 되고, 앱이 다시 켜진 뒤에도 옛 이름은 다시 나오지 않는다 |
| `hardware/e_stop` | `std_msgs/Bool`, latched, 0.5 초마다 | 걸렸는지 알리기만 한다. 이 토픽을 내도 아무것도 바뀌지 않는다 |
| `hardware/e_stop_level` | `std_msgs/String`, latched, 0.5 초마다 | 숫자를 알리기만 한다: `0` · `1`, 풀려 있으면 빈 글. 이 토픽을 내도 아무것도 바뀌지 않는다 |

| 걸린 동안 | `0` (E-STOP) | `1` (E-PAUSE) |
|---|---|---|
| 바퀴 | 토크 없음: 달리던 로봇은 더 굴러가고, 비탈에서는 구른다 | 속도 0 으로 버틴다 |
| 팔 | 토크 없음: **떨어진다** | 누른 순간의 자세로 버틴다 |
| 그리퍼 | 토크 없음: 놓친다 | 쥔 채로 있다 |
| 이 앱의 액션 goal | 취소한다. 그동안 새로 온 것도 취소한다. 미션 · 파일럿이 듣는 `trajectory_execution_event` `"stop"` 은 이 앱에만 낸다 | 같다 |
| 모터 다시 켜기 (`reboot_arm`) | 거절한다: 다시 켠 관절은 토크가 들어온다 | 거절한다: 스스로 움직여 돌아온다 |
| 토크 끄기 (`arm/set_torque`, `wheel/set_torque`, 관절 하나씩) | 받는다: 풀어도 꺼진 채로 있다 | 거절한다: 팔이 떨어지고 바퀴가 구른다 |
| 토크 켜기 | 거절한다 | 꺼져 있는 팔 관절에만 간다. 켜져 있는 관절은 그대로 둔다: 다시 켜면 그리퍼가 쥔 힘을 잃는다. 켜졌는지 모를 때 (켠 직후, 다시 붙은 뒤) 는 거절한다 |
| 보드가 다시 붙음 | 바로 토크를 푼다 | 누른 순간의 자세로 버틴다 |

**`0` 을 풀면 토크가 다시 켜진다.** 옛 목표가 아니라 그때의 자세를 잡는다. 누를 때 토크가 없던 것 (사람이 손으로 끌던 팔) 은 없는 채로 둔다. 보드가 안 붙어 있으면 토크를 돌려줄 수 없으므로 풀기를 거절한다.

**사람이 팔에 끼었을 때:** E-STOP 을 누른다. 팔이 떨어지니 잡고 한다.

**명령이 끊긴 것은 정지가 아니다:** 바퀴는 서고, 팔은 토크를 쥔 채 그 자세로 있다.

풀어도 저절로 이어지는 것은 없다. goal 은 사라졌고, 풀기 전부터 이어 오는 명령으로는 아무것도 움직이지 않는다. 바퀴는 속도 0 명령을 한 번 받은 뒤부터 듣는다: 조종간을 1 초쯤 놓았다가 다시 민다 (취소된 주행은 0 을 내고 끝나고, 마지막 `cmd_vel` 뒤 0.5 초가 지나면 컨트롤러가 0 을 쓰고, velocity smoother 가 0 까지 내려오는 데 0.5 초까지 걸린다). 팔은 목표가 0.5 초 그대로 있다가 바뀐 뒤부터 듣는다. 취소한 goal 이 아직 안 끝났으면 기다리지 않고 바로 거절하며 그 이름을 말한다: 끝난 뒤 다시 푼다.

움직이게 하는 명령이 아직 들어오고 있어도 `still commanded: arm_joint_command` 라고 답하며 거절한다: 붙들고 있는 슬라이더, 조종간, `topic pub`, 다른 프로그램. 손을 떼고 마지막 명령에서 2 초 뒤에 다시 푼다. 들어오는 토픽을 보므로 (파라미터 `cmd_vel_topics`: `cmd_vel` · `cmd_vel_teleop`, `arm_command_topics`: `arm_joint_command`) mux 를 거쳐 온 것도 센다. 바퀴의 0 속도는 세지 않는다. **못 보는 것:** 2 초보다 드물게 되풀이하는 명령, 2 초 넘게 쉬었다가 다시 내는 프로그램. 푼 뒤에 오는 다음 것은 새 명령으로 받아 로봇이 움직이니, 그런 프로그램은 먼저 끈다.

마지막 누름보다 먼저 보낸 풀기 (느린 연결, 다른 화면) 도 아무리 늦게 와도 거절한다. 장치가 스스로 건 E-STOP 도 이름이 따로 있는 누름이라, 그보다 먼저 있던 누름을 푸는 것으로는 풀리지 않는다. 보드가 안 붙어 있을 때 누르면 그렇다고 답한다: 잠기기는 하지만 모터에 닿은 것은 없다.

누르기는 지도 저장 같은 이 App 의 다른 서비스를 기다리지 않는다.

잠금은 모든 노드의 아래, `OpenCrBaseHardware` 에 있다. `write` · `write_arm` · `reboot_arm` 과 `set_*_torque` 셋이 이것을 지나야 보드로 간다 (`send_wheels` · `send_arm` · …). 직접 만든 장치는 `send_*` 를 구현한다. 보드로 가는 함수를 더하면서 E-STOP 이 걸렸을 때 어떻게 할지 정하지 않으면 `tests/test_e_stop.cpp` 가 떨어진다.

**소프트웨어다.** 앱과 USB 가 살아 있어야 하고, 앱을 다시 켜면 풀려 있다. 보드는 들은 대로 있다: E-STOP 이 걸린 채 앱이 다시 켜지면, E-STOP 을 한 번 눌렀다 풀 때까지 바퀴와 팔에 토크가 없다. 그래서 앱은 켜질 때 토크를 켜면 안 된다: 보드가 켜질 때 스스로 켠다. 로봇이 답하지 않으면 보드의 전원 스위치로 끈다. 명령이 끊기면 펌웨어가 0.5 초 뒤 바퀴를 세우고, 1.5 초 뒤 팔이 지금 자세를 지키게 한다.

## 시작하기

블록을 순서대로 복사해 실행한다. 각 블록은 macOS 와 깨끗한 Ubuntu 24.04, 26.04 머신에서 적힌 그대로 실행해 확인했다 — OpenCR 보드는 없어도 된다.

### 1. 준비물

CMake 3.25 이상, C++20 컴파일러, git, zlib · zstd · libsodium (srf-engine 용). 드라이버 자체는 POSIX 시리얼 호출만 쓴다. 보드 펌웨어를 굽는 데는 별도 도구가 필요하다 ([firmware/README.md](firmware/README_KO.md)).

**macOS** — Xcode Command Line Tools (컴파일러, git, zlib) 와 CMake 용 [Homebrew](https://brew.sh):

```bash
xcode-select --install
brew install cmake zstd libsodium
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev libsodium-dev
```

macOS 에서는 Apple Clang 21 (Xcode 27) + CMake 3.28, Ubuntu 24.04 에서는 GCC 13 + CMake 3.28, Ubuntu 26.04 에서는 GCC 15 + CMake 4.2 로 테스트했다.

### 2. 소스 받기

```bash
git clone https://github.com/dooboostore-robotics/opencr-srf.git && cd opencr-srf
```

### 3. 구성 (configure)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

이 드라이버는 [srf-engine](https://github.com/dooboostore-robotics/srf-engine) 과 [srf-control](https://github.com/dooboostore-robotics/srf-control) 이 필요하다. 이 저장소 옆에 체크아웃이 있으면 (`../srf-engine`, `../srf-control`, 또는 `-DSRF_ENGINE_DIR=/path` · `-DSRF_CONTROL_DIR=/path`) 그걸 쓰고, 없으면 첫 configure 때 GitHub 에서 받아오므로 (`-DSRF_ENGINE_GIT_TAG=main`) 네트워크 연결이 필요하다. 빌드를 빠르게 하려면 `-G Ninja` 를 붙인다 (`brew install ninja` / `sudo apt install ninja-build`).

### 4. 빌드

```bash
cmake --build build -j 4
```

### 5. 테스트

```bash
ctest --test-dir build --output-on-failure
```

`100% tests passed, 0 tests failed out of 1` 이 나와야 한다 (`opencr_srf_tests`: 펌웨어 라인 프로토콜, 자이로 바이어스 추적, 오래된 팔 명령 필터, 시리얼 연결, `OpenCrNode`, `TorqueNode`).

### 6. 실행해 보기

```bash
SRF_TEST_FILTER=pty ./build/opencr_srf_tests
```

실제 시리얼 코드(`OpenCrHardware`)를 보드 역할을 하는 의사 터미널(pseudo-terminal)에 연결해 돌린다: 연결하고, 상태 라인(바퀴 위치, 배터리)과 IMU 라인을 파싱하고, 바퀴 명령을 보내고, 연결을 끊었다가 다시 연결한다. `[ OK ] opencr_serial_pty_roundtrip` 과 `all tests passed (1 ran)` 이 나와야 한다. 실제 로봇에서는 [펌웨어](firmware/README_KO.md)를 굽고, [udev 규칙](#고정-장치-이름-udev)을 설정한 뒤, [srf 프로젝트에서 사용하기](#srf-프로젝트에서-사용하기)에 나온 대로 `OpenCrHardware` 로 노드를 만든다.

### 7. 내 프로젝트에서 사용하기

CMake FetchContent 를 쓰면 손으로 clone 할 것이 없다 (프로젝트에 이미 `srf_engine::srf_engine` · `srf_control::srf_control` 이 없으면 srf-engine · srf-control 도 함께 받아온다):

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

또는 `libs/` 아래 git submodule 로 넣을 수도 있다 ([srf-examples](https://github.com/dooboostore-robotics/srf-examples) 가 쓰는 방식). engine 을 먼저 넣는다:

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

`GIT_TAG main` 은 최신 커밋을 따라간다. 재현 가능한 빌드가 필요하면 커밋 해시로 고정한다. 노드를 만드는 코드는 다음 섹션에 있다.

### 8. 문제 해결

- **`CMake 3.25 or higher is required`** — CMake 가 너무 오래됐다 (Ubuntu 22.04 기본은 3.22). [Kitware APT 저장소](https://apt.kitware.com/)나 `pip install cmake` 로 새 버전을 설치한다.
- **첫 configure 가 `srf_engine` 에서 멈추거나 실패함** — GitHub 에서 srf-engine 을 clone 하는 중이다. 네트워크/프록시를 확인하거나, 이 저장소 옆에 직접 clone 한 뒤 (`git clone https://github.com/dooboostore-robotics/srf-engine.git ../srf-engine`) 다시 configure 한다.
- **Linux 에서 `/dev/ttyACM0` 을 열 때 `Permission denied`** — 자신을 `dialout` 그룹에 추가하거나 (`sudo usermod -aG dialout $USER` 후 다시 로그인) [udev 규칙](#고정-장치-이름-udev)을 설치한다.
- **연결은 됐는데 아무것도 안 움직임** — 보드에 아직 ROBOTIS 기본 펌웨어가 올라가 있는데, 이 펌웨어는 다른 프로토콜을 쓴다. [firmware/](firmware/README_KO.md) 에 있는 펌웨어를 굽는다. 노드의 `diagnostics` 상태(`srf topic echo diagnostics`)에서 잘못된 라인 수와 마지막 오류를 볼 수 있다.
- **컴파일러나 CMake 버전을 바꾼 뒤 이상한 오류가 남** — 새 빌드 디렉터리로 configure 하거나 `build/` 를 지운다.
- **빌드 중 머신이 극도로 느려지거나 컴파일러가 강제 종료됨** — 기본 Makefile 생성기에서 숫자 없이 `-j` 를 쓰면 모든 컴파일 작업을 한꺼번에 시작한다. 그래서 여기 빌드 명령은 `-j 4` 로 적혀 있다. 코어와 RAM 이 더 많으면 숫자를 올리거나 (작업당 약 1 GB), 알아서 적당한 수를 고르는 `-G Ninja` 로 configure 한다.

## srf 프로젝트에서 사용하기

[시작하기 › 7](#7-내-프로젝트에서-사용하기) 처럼 라이브러리를 빌드에 추가한 뒤 노드를 만든다:

```cpp
#include "opencr_srf/nodes/opencr_node.hpp"
#include "opencr_srf/opencr_hardware.hpp"
#include "srf_control/control_manager.hpp"
#include "srf_engine/sensor/sensor_manager.hpp"

constexpr double kWheelRadius = 0.033, kWheelSeparation = 0.287;   // TurtleBot3 Waffle Pi
srf_control::ControlManager controls(context);   // 읽기 · 쓰기 루프: node 보다 먼저 만든다
opencr_srf::OpenCrNode opencr(context, controls,
    std::make_unique<opencr_srf::OpenCrHardware>(kWheelRadius, kWheelSeparation, "/dev/opencr"));
// controller 들(srf_control::ControllerManagerNode)이 opencr.control() 의 interface 를 claim 한 뒤, 루프를 한 번 시작:
context.sensors().start();
controls.start();
// 끝낼 때: controls.stop() 을 먼저, 그다음 context.sensors().stop()
```

| 노드 파라미터 | 기본값 |
|---|---|
| `wheel_radius` / `wheel_separation` | `0.033` / `0.287` m (읽기 전용: 시리얼 장치 값과 같아야 해서 켤 때 정함) |
| `control_read_period` / `control_write_period` | `0.02` / `0.02` s |
| `imu_topic` / `imu_frame` / `imu_period` | `imu` / `imu_link` / `0.02` s (토픽과 프레임은 읽기 전용) |
| `diagnostics_period` / `data_timeout` | `1.0` / `2.0` s |
| `diagnostics_name` / `hardware_id` | `OpenCR` / `""` (= 포트) |
| `enable_imu` | `true` (IMU 를 낸다. 실행 중에 바꿀 수 있다) |

노드는 보드 상태를 1초마다 `diagnostics` 로 낸다: 연결 여부, 포트, 잘못된 라인 수, 오류 수, 마지막 오류, 상태 경과 시간, 배터리, 바퀴 온도와 전류, 가동 시간. 여기의 오류는 바퀴와 보내기의 것이고, 팔 모터의 오류는 `arm_status().error` 에 있다. 팔이 없으면 잘못된 라인 수가 5초마다 하나씩 는다: 펌웨어가 팔을 찾는 중이라고 알리는 줄을 드라이버가 읽지 않기 때문이다.

`OpenCrHardware(wheel_radius, wheel_separation, port, baud, command_period, command_timeout, left_dir, right_dir, max_wheel)`:

| 인자 | 기본값 | 의미 |
|---|---|---|
| `port` | — | 시리얼 포트. 보통 `/dev/opencr` (아래 udev 참고). |
| `baud` | `115200` | |
| `command_period` | `0.02` | `tick()` 이 바퀴 명령을 보내는 간격 [s]. |
| `command_timeout` | `0.5` | 이 시간 동안 `write()` 가 없으면 바퀴를 멈춤 (펌웨어 자체의 0.5 s watchdog 과 별도로). `write()` 와 `tick()` 을 직접 부르는 코드에만 해당한다: `OpenCrNode` 에서는 제어 루프가 매번 쓴다. |
| `left_dir`, `right_dir` | `1.0` | 바퀴 방향 부호. 바퀴가 반대로 달려 있으면 뒤집어야 한다. |
| `max_wheel` | `8.0` | 바퀴 속도 상한 [rad/s]. |

## 고정 장치 이름 (udev)

```bash
sudo cp udev/99-opencr.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger   # → /dev/opencr
```

## 뷰어 플러그인

![웹 뷰어의 OpenCR 패널: 배터리 전압, 바퀴 온도 · 전류, 연결 상태, 켜진 시간, Beep 버튼](docs/images/opencr-panel.png)

*시뮬레이션 보드를 보는 웹 패널: 배터리 · 온도 · 전류는 시뮬레이터가 만든 값이다.*

[srf-viz](https://github.com/dooboostore-robotics/srf-viz) 뷰어(Qt, 터미널, 웹)용 선택 패널로, `OpenCrNode` 가 내는 보드의 `diagnostics` 상태를 보여 준다: 레벨과 메시지, **배터리 전압 (3S 팩 기준 ≈ %), 바퀴 온도와 전류, 마지막 오류**, 링크 카운터, 가동 시간. 3초 동안 아무것도 오지 않으면 "no data" 로 표시한다. Qt 와 웹 패널에는 로봇의 `buzzer` 서비스(`opencr_srf::BuzzerRequest`, `opencr_srf/buzzer.hpp`)를 호출하는 **Beep** 버튼도 있다 (웹 뷰어에서는 `host.beep` → gateway 의 `buzzer` RPC 를 거침). 로봇 앱이 그런 서비스를 제공하지 않으면 아무 일도 하지 않는다. Beep 말고는 토픽만 읽고 장치에는 손대지 않으므로, 다른 머신의 뷰어에서도 동작한다.

| 뷰어 | 라이브러리 (`viz/`) | 뷰어 main 에서 등록 | Plugin id |
|---|---|---|---|
| Qt | `opencr_srf::viz_qt` (`viz/qt/opencr_srf_qt_plugin.hpp`) | `opencr_srf::viz::register_qt_plugin(registry);` | `opencr` (dock "OpenCR") |
| 터미널 | `opencr_srf::viz_tui` (`viz/tui/opencr_plugin.hpp`) | `registry.add("opencr", [] { return std::make_unique<opencr_srf::viz::OpenCrTuiPlugin>(); });` | `opencr` (메인 메뉴, 키 `c` → "OpenCR (보드 · 배터리)" 화면) |
| 웹 | `opencr_srf::viz_web` (`viz/web/opencr_srf_web_plugin.hpp`) | `opencr_srf::viz::register_web_plugin(registry);` | `opencr` (panel "OpenCR") |

각 `register_*_plugin` 은 상태 이름을 선택 인자로 받는다 — 노드의 `diagnostics_name` 이며 기본값은 `"OpenCR"` 이다. 웹 플러그인은 `srf_viz::web::VizWebPlugin` 이다: `configure()` 가 이 저장소의 `artifacts/viz/web` (`viz/web/front/*.ts` 로 지은 `opencr_srf.js` 가 들어 있음)를 gateway 의 정적 폴더에 추가하고 `imu` 를 전달하므로, 앱에 JS 를 복사할 필요가 없다.

각 라이브러리는 해당 srf-viz target (`srf_viz::qt`, `srf_viz::tui`, `srf_viz::web`)이 있을 때만 빌드된다. 뷰어 앱은 srf-viz 빌드 안에서 빌드되는데 srf-viz 는 이 드라이버를 추가하지 않으므로, 앱 뷰어가 직접 `viz/` 를 추가한다 — 여러 번 추가해도 안전하다:

```cmake
add_subdirectory(<path>/opencr-srf/viz ${CMAKE_CURRENT_BINARY_DIR}/opencr_srf_viz)
target_link_libraries(my_viz_web PRIVATE opencr_srf::viz_web)   # 또는 opencr_srf::viz_qt · opencr_srf::viz_tui
```

이 저장소의 `CMakeLists.txt` 도 마지막에 `add_subdirectory(viz)` 가 있어서, srf-viz 가 드라이버보다 먼저 추가돼 있으면 플러그인을 빌드한다. 예: srf-examples 의 `recycling-ws/viz/web`, `default-ws/viz/web`, `default-ws/viz/qt`.

## 시뮬레이터

물리 엔진 위에 `opencr_srf::OpenCrBaseHardware` 를 구현하고, 그 참조를 같은 `OpenCrNode` 에 넘긴다 (`OpenCrNode node(context, controls, my_sim_board);` — 빌려 쓰는 것이지 소유하지 않음). controller, odometry 와 그 위의 모든 것이 실제 로봇과 똑같은 인터페이스를 보게 된다.

`simulator/` 에 [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator) 용으로 그런 보드가 있다: `opencr_srf::simulator::SimulatedOpenCrHardware` (`opencr_srf/simulator/simulated_opencr_hardware.hpp`), 로봇의 `DriveMount` 와, 있으면 `ArmMount` 를 쓰는 시뮬레이터 플러그인이다. 엔코더 눈금, IMU 잡음과 바이어스, 모터 전류를 더한다.

```cmake
add_subdirectory(<path>/opencr-srf/simulator ${CMAKE_CURRENT_BINARY_DIR}/opencr_srf_simulator)  # srf-simulator 뒤에
target_link_libraries(my_simulator PRIVATE opencr_srf::simulator)   # 부저를 스피커로 들으려면 + opencr_srf::simulator_audio (Qt 6 Multimedia)
```

| `SimulatedOpenCrOptions` | 기본값 | 의미 |
|---|---|---|
| `noisy` | `true` | `false`: 잡음 없이 |
| `seed` | `42` | 잡음의 씨앗 |
| `buzzer` | 비어 있음 | 부저가 울릴 때 부르는 함수, 예: `SimulatedBuzzer::play`. 비우면 글로만 찍는다 |

## 잰 값

로봇에서 아직 재지 않았다: CPU, 명령부터 바퀴까지의 늦음, IMU 잡음, 오도메트리 정확도, 뽑았다 꽂은 뒤 돌아오는 시간.

## 디렉터리 구조

```
include/opencr_srf/  nodes/opencr_node.hpp  nodes/torque_node.hpp  buzzer.hpp  opencr_base_hardware.hpp  opencr_protocol.hpp  opencr_hardware.hpp  opencr_control.hpp  opencr_imu_sensor.hpp
src/                 nodes/opencr_node.cpp  nodes/torque_node.cpp  opencr_protocol.cpp  opencr_hardware.cpp  opencr_control.cpp  opencr_imu_sensor.cpp
tests/               test_opencr.cpp  test_opencr_hardware.cpp  test_opencr_node.cpp
firmware/            turtlebot_opencr/ (Arduino sketch) + setup/compile/upload scripts
udev/                99-opencr.rules
docs/                architecture.md  messages.md
simulator/                 srf-simulator 용 시뮬 OpenCR 과 부저 — "시뮬레이터" 참고
viz/                 viewer plugins: core/ (공통) qt/ tui/ web/ tests/ — see "Viewer plugins"
```

## 라이선스

MIT — [LICENSE](LICENSE) 참고.
