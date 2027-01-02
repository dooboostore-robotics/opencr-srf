[English](architecture.md) · 한국어

# 구조

> **요약**: `OpenCrNode` 가 보드 하나를 돌린다. `OpenCrHardware` 은 펌웨어와 글 줄로 말한다: 읽기는 자기 스레드가, 쓰기는 제어 루프가 한다. `OpenCrControl` 은 바퀴와 팔을 컨트롤러에 내주고, `OpenCrImuSensor` 는 `imu` 를 내며, `TorqueNode` 로 다른 노드가 모터를 켜고 끌 수 있다. 줄이 끊기면 펌웨어가 스스로 바퀴를 세운다. 토픽과 파라미터는 [README](../README_KO.md), 줄은 [메시지](messages_KO.md) 에 있다.

## 부분

```mermaid
flowchart LR
    CM["DeviceManager"] <--> CO
    subgraph N["OpenCrNode"]
        CO["OpenCrControl"]
        IM["OpenCrImuSensor"]
        TI["진단<br/>타이머"]
    end
    TN["TorqueNode"] <--> DEV
    CO <--> DEV["OpenCrBaseHardware"]
    DEV --> IM
    DEV --> TI
    DEV --- SER["OpenCrHardware"]
    DEV -.- SIM["SimulatedOpenCrHardware"]
    SER <-->|글 줄| FW["펌웨어"]
```

| 부분 | 코드 | 하는 일 |
|---|---|---|
| 노드 | `OpenCrNode` | 파라미터, 장치 시작, 아래 둘을 등록, `diagnostics` |
| 하드웨어 인터페이스 | `OpenCrControl` | srf-control 에 주는 관절 상태와 명령 |
| 센서 | `OpenCrImuSensor` | 가장 새 IMU 줄을 낸다 |
| 토크 | `TorqueNode` | `set_torque` 서비스들과 20 Hz 의 토크 상태. 직접 만들어야 한다 |
| E-STOP | `EStopNode` | 서비스와 상태. 어느 `Hardware` 에나 쓴다: `0` 은 토크를 풀고 `1` 은 쥔다. 직접 만들어야 한다. 잠금 자체는 `OpenCrBaseHardware` 에 있다 |
| 인터페이스 | `OpenCrBaseHardware` | 이들 모두가 말을 거는 상대 |
| 장치 | `OpenCrHardware` | 시리얼 포트, 바퀴 속도, 팔 목표 유지, 다시 잇기 |
| 줄 도움 함수 | `opencr_protocol.hpp` | 해석하고 만들기, `GyroBias`. 시리얼 포트가 없어 따로 시험한다 |
| 대역 | `opencr_srf::simulator::SimulatedOpenCrHardware` | 같은 인터페이스. srf-simulator 가 값을 준다 |
| 펌웨어 | `firmware/turtlebot_opencr` | 모터를 돌린다. 자기 watchdog 이 있다 |

## 스레드

| 스레드 | 도는 것 | 참고 |
|---|---|---|
| 읽기 | `OpenCrHardware::reader_loop` | 바이트를 최대 100 ms 기다려 줄을 해석하고, 포트를 다시 연다 |
| 제어 루프 | `context.devices()` → `OpenCrControl::read`, `write` | 앱의 모든 제어에 스레드 하나, 기본 0.02 초마다. `write` 가 줄도 보낸다 |
| 센서 루프 | `context.devices()` → `OpenCrImuSensor::read` | 앱의 모든 센서에 스레드 하나, `imu_period` 마다 |
| `OpenCrNode` 의 콜백 | 그 노드의 strand | 진단 타이머와 파라미터 바꾸기 |
| `TorqueNode` 의 콜백 | 그 노드의 strand | 두 서비스와 20 Hz 타이머 |

시뮬레이션 시각에서는 두 루프에 자기 스레드가 없다: 시각을 움직이는 스레드가 돌린다.

## 흐름

명령 하나, 그다음 케이블이 빠졌을 때:

```mermaid
sequenceDiagram
    participant C as 컨트롤러
    participant O as OpenCrControl
    participant S as OpenCrHardware
    participant B as OpenCR
    loop 20 Hz
        B->>S: S, I, M 줄
    end
    loop 0.02 초마다
        O->>S: 가장 새 상태 읽기
        O->>C: 관절 상태
        C->>O: 바퀴와 팔 명령
        O->>S: write, tick
        S->>B: C 줄: 바퀴 속도
        opt 팔 목표가 바뀜, 또는 300 ms 지남
            S->>B: A 줄: 팔 목표
        end
    end
    B--xS: 케이블 빠짐
    Note over B: C 없이 0.5 초: 바퀴 멈춤<br/>A 없이 1.5 초: 팔은 그 자세 유지
    Note over S: 포트를 닫는다
    Note over C,O: 관절 상태는 마지막 값 그대로
    loop 열릴 때까지 1 초쯤마다
        S->>B: 포트 열기
    end
    Note over S: 다시 보낼 때까지 토크는 unknown
    S->>B: C 줄, 새 명령이 올 때까지 팔 목표 없음
```

- 해석할 수 없는 줄은 버리고 `bad_lines` 에 센다. 숫자로 된 모르는 줄은 무시한다.
- 제어 루프는 컨트롤러가 명령을 바꾸지 않아도 매번 쓴다: 그때는 마지막 바퀴 속도를 다시 보낸다. 그래서 컨트롤러는 자기 입력이 끊기면 스스로 0 을 넣어야 한다. `OpenCrHardware` 의 `command_timeout` 은 `write()` 와 `tick()` 을 직접 부르는 프로그램에만 도움이 된다. 제어 루프가 멈추면 펌웨어의 watchdog 이 바퀴를 세운다.
- 컨트롤러가 진짜 목표를 쓰고 보드가 팔이 있다고 알리기 전에는 팔에 아무것도 보내지 않는다. 새 목표는 아무리 잦아도 0.05 초마다 나간다.
- 팔 목표는 명령을 주던 쪽이 사라져도 300 ms 마다 다시 보낸다. 안 그러면 1.5 초 뒤에 펌웨어가 처진 자세를 새 목표로 삼는다.
- 토크를 켜고 끄거나 포트를 다시 연 뒤에는, 컨트롤러가 여전히 되풀이하는 명령을 관절마다 바뀔 때까지 막아 둔다 (`StaleArmCommand`). 그래서 팔이 옛 자세로 튀어 돌아가지 않는다. 포트가 닫혀 있는 동안, 그리고 joint1 … joint4 가 모두 자리를 알릴 때까지 (시작할 때와 포트를 다시 연 뒤) `OpenCrControl::read()` 는 `false` 를 돌려준다: `JointTrajectoryControllerNode` 는 아무것도 보내지 않고, 돌던 궤적은 취소로 끝나며 이어서 하지 않는다. 팔이 없으면 늘 `false` 다. 바퀴는 이것과 상관없다. 바퀴는 다음 `cmd_vel` 을 따른다.
- **아는 한계**: 케이블이 빠지면 그리퍼에 쥔 물건을 떨어뜨릴 수 있다. 명령 없이 1.5 초가 지나면 펌웨어는 지금 그리퍼 자리도 목표로 삼고, 드라이버는 스스로 다시 닫지 않는다: 떨어뜨리는 편이 옛 목표를 되풀이하는 것보다 덜 위험하다.
- 바퀴가 서 있는 동안 (0.02 rad/s 아래, 열째 IMU 줄부터) `GyroBias` 가 자이로의 치우침을 따라가며 뺀다.
- IMU 메시지의 스탬프는 센서 루프가 줄을 가져갈 때 찍는다.
- `stop()` 은 `C,0,0` 을 보내고, 읽기 스레드를 끝낸 다음에야 포트를 닫는다.

`diagnostics` 는 매번 새로 정한다:

| Level | 글 | 언제 |
|---|---|---|
| 0 정상 | `ok` | |
| 1 경고 | `no board status yet` · `board status is stale` | 포트는 열렸는데 `S` 줄이 아직 안 왔거나, 마지막 것이 `data_timeout` 보다 오래됐다 |
| 2 오류 | `not connected` | 포트가 안 열려 있다 |

## 상태

펌웨어는 토크를 알려 주지 않는다. 드라이버가 자기가 보낸 것을 팔 관절마다, 그리고 바퀴에 대해 기억한다:

```mermaid
stateDiagram-v2
    [*] --> unknown
    unknown --> on: on 을 보냄
    unknown --> off: off 를 보냄
    on --> off: off 를 보냄
    off --> on: on 을 보냄
    on --> unknown: 다시 이어짐, 또는 보내기 실패
    off --> unknown: 다시 이어짐, 또는 보내기 실패
```

- 보드가 팔이 있다고 알리기 전에는 팔 토크 줄을 실패로 친다: 그때 펌웨어는 그 줄을 무시한다.
- 팔 모터를 재부팅하면 그 관절은 켜진 상태로 남는다.
- `arm_torque()` 는 관절이 하나라도 켜져 있으면 on, 다섯이 다 꺼져 있으면 off 다.
- `TorqueNode` 는 보드가 안 이어졌거나 마지막 상태가 `data_timeout` (0.15 초) 보다 오래됐을 때도 `unknown` 을 낸다.

## 메시지

시리얼 줄과 `buzzer` 서비스는 여기서 정의한다. [메시지](messages_KO.md) 를 보라. 나머지는 [srf-engine](https://github.com/dooboostore-robotics/srf-engine) (`srf_engine/msgs.hpp`) 의 것이고 필드는 ROS 2 메시지와 같다: `sensor_msgs/Imu`, `diagnostic_msgs/DiagnosticArray`, `std_msgs/String`, `std_srvs/SetBool`.
