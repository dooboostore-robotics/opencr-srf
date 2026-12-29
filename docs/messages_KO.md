[English](messages.md) · 한국어

# 시리얼 줄과 buzzer 서비스

> **요약**: `OpenCrHardware` 과 펌웨어 사이의 글 줄 (USB 시리얼, 115200 baud, ASCII, 한 줄에 하나, 칸은 쉼표로 나눔, SI 단위), 그것을 읽어 담는 구조체 둘, 그리고 `buzzer` 서비스. 펌웨어가 줄을 받아 하는 일과 오류 값은 [firmware/README.md](../firmware/README_KO.md) 에 있다.

```mermaid
classDiagram
    class OpenCrBaseHardware {
        status()
        arm_status()
        buzzer()
    }
    class BoardStatus {
        10 x double
    }
    class ArmStatus {
        position, velocity, current, temperature
        error
        present
    }
    class BuzzerRequest {
        int32 frequency
        int32 duration
    }
    class BuzzerResponse {
        bool success
        string message
    }
    OpenCrBaseHardware --> BoardStatus : S 줄
    OpenCrBaseHardware --> ArmStatus : M 과 F 줄
    BuzzerRequest ..> OpenCrBaseHardware : 앱이 buzzer() 를 부른다
    BuzzerRequest --> BuzzerResponse : 답
```

## 컴퓨터 → 보드

관절의 차례는 늘 `joint1` … `joint4`, 그리퍼다. 빈 칸은 그 모터를 그대로 둔다.

| 줄 | 칸 | 단위 | 보내는 쪽 |
|---|---|---|---|
| `C,l,r` | 바퀴 속도, 왼쪽과 오른쪽 | rad/s, 소수 4 자리 | `tick()`, `command_period` 마다 |
| `T,0` · `T,1` | 바퀴 토크 | | `set_wheel_torque` |
| `A,j1,j2,j3,j4,g` | 팔 목표. 여섯째 칸 (그리퍼 전류, A) 은 펌웨어가 알지만 보내지 않는다 | rad, 그리퍼 m, 소수 5 자리 | `write_arm`, 그리고 300 ms 마다 `tick()` |
| `AT,0` · `AT,1` · `AT,` + 5 칸 | 팔 토크, 모두 또는 관절마다 | | `set_arm_torque`, `set_arm_torque_joints` |
| `AR,` + 5 칸 | `1` = 이 팔 모터를 재부팅 | | `reboot_arm`, `reboot_arm_all` |
| `B,f,d` | 소리의 높이와 길이 | Hz, ms | `buzzer`, 100–8000 Hz 와 10–2000 ms 로 제한 |
| `R` · `R,l,r` | 바퀴 모터 재부팅 | | 드라이버는 안 보낸다. `firmware/test-firmware --reboot --yes` 를 쓴다 |

## 보드 → 컴퓨터

| 줄 | 속도 | 가는 곳 |
|---|---|---|
| `S` + 값 10 개 | 20 Hz | `BoardStatus`, 바퀴 관절 상태 |
| `I` + 값 10 개 | `S` 마다 그 뒤 | `sensor_msgs/Imu` |
| `M` + 값 15 개 + 온도 5 개 | `I` 마다 그 뒤, 팔이 있을 때만 | `ArmStatus`, 팔 관절 상태 |
| `E,l,r` | 바뀔 때, 오류 중에는 1 초마다 | `diagnostics` 의 `last_error` 와 `errors` |
| `F` + 값 5 개 | 바뀔 때, 오류 중에는 1 초마다, 아니면 5 초마다. 팔이 있을 때만 | `ArmStatus::error` |
| `D,id:model,…` | 팔을 못 찾는 동안 5 초마다 | 읽지 않는다: 틀린 줄로 센다 (모델 자리의 `x` = 답 없음) |

### `S` → `BoardStatus`

모두 `double` 이고, 알기 전에는 수가 아니다 (NaN). 앞의 값 다섯이 없는 줄은 틀린 줄이다.

| # | 칸 | 단위 | 뜻 |
|---|---|---|---|
| 1 | `left_position` | rad | 여러 바퀴를 돌아도 계속 더해진다 |
| 2 | `left_velocity` | rad/s | |
| 3 | `right_position` | rad | |
| 4 | `right_velocity` | rad/s | |
| 5 | `uptime_ms` | ms | 보드를 켠 뒤로 |
| 6 | `left_current` | A | |
| 7 | `right_current` | A | |
| 8 | `left_temperature` | °C | |
| 9 | `right_temperature` | °C | |
| 10 | `battery_voltage` | V | |

### `I` → `sensor_msgs/Imu`

| # | 칸 | 단위 | 뜻 |
|---|---|---|---|
| 1–3 | `angular_velocity` x, y, z | rad/s | 드라이버가 따라가던 치우침을 뺀다 |
| 4–6 | `linear_acceleration` x, y, z | m/s² | |
| 7–10 | `orientation` w, x, y, z | | 보드에서 셈한 것. 메시지의 차례는 x, y, z, w |

공분산은 0 그대로다.

### `M` 과 `F` → `ArmStatus`

다섯 칸짜리 배열들이다.

| 칸 | 타입 | 단위 | 어디서 |
|---|---|---|---|
| `position` | double | rad, 그리퍼 m | `M` 1, 4, 7, 10, 13. `nan` = 아직 못 읽음 |
| `velocity` | double | rad/s, 그리퍼 m/s | `M` 2, 5, 8, 11, 14 |
| `current` | double | A | `M` 3, 6, 9, 12, 15. 관절 상태의 `effort` |
| `temperature` | double | °C | `M` 16–20. −1 = 모름 |
| `error` | int | | `F` 1–5: 0 정상, −1 답이 없거나 모름, 그 밖은 합: 1 입력 전압, 4 과열, 8 엔코더, 16 전기 충격, 32 과부하 |
| `present` | bool (하나) | | `joint1` … `joint4` 가운데 하나라도 자리를 안다 |

`E` 는 두 바퀴에 같은 오류 값을 쓴다.

## 서비스 `buzzer`

`opencr_srf/buzzer.hpp` 에 있고 이름은 `opencr_srf::BUZZER_SERVICE` 다. 드라이버는 정의만 한다: 서비스를 열고 `OpenCrBaseHardware::buzzer` 를 부르는 것은 로봇 앱이다. ROS 2 에는 이런 메시지가 없다.

`opencr_srf/srv/Buzzer_Request`:

| 칸 | 타입 | 단위 | 기본값 |
|---|---|---|---|
| `frequency` | int32 | Hz | 2000 |
| `duration` | int32 | ms | 150 |

`opencr_srf/srv/Buzzer_Response`:

| 칸 | 타입 | 뜻 |
|---|---|---|
| `success` | bool | |
| `message` | string | |

프로세스 사이에서 쓰려면 양쪽이 먼저 `opencr_srf::register_buzzer_codecs()` 를 부른다.
