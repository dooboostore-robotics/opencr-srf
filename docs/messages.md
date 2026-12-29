English · [한국어](messages_KO.md)

# Serial lines and the buzzer service

> **Summary**: the text lines between `OpenCrHardware` and the firmware (USB serial, 115200 baud, ASCII, one line each, fields separated by commas, SI units), the two structs they are read into, and the `buzzer` service. How the firmware acts on a line and its error values are in [firmware/README.md](../firmware/README.md).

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
    OpenCrBaseHardware --> BoardStatus : S line
    OpenCrBaseHardware --> ArmStatus : M and F lines
    BuzzerRequest ..> OpenCrBaseHardware : the app calls buzzer()
    BuzzerRequest --> BuzzerResponse : answer
```

## Computer → board

Joints are always in the order `joint1` … `joint4`, gripper. An empty field leaves that motor as it is.

| Line | Fields | Unit | Sent by |
|---|---|---|---|
| `C,l,r` | wheel speed, left and right | rad/s, 4 decimals | `tick()`, every `command_period` |
| `T,0` · `T,1` | wheel torque | | `set_wheel_torque` |
| `A,j1,j2,j3,j4,g` | arm target; a sixth field, the gripper current in A, is understood by the firmware but not sent | rad, gripper m, 5 decimals | `write_arm`, and `tick()` every 300 ms |
| `AT,0` · `AT,1` · `AT,` + 5 fields | arm torque, all or by joint | | `set_arm_torque`, `set_arm_torque_joints` |
| `AR,` + 5 fields | `1` = reboot this arm motor | | `reboot_arm`, `reboot_arm_all` |
| `B,f,d` | tone and duration | Hz, ms | `buzzer`, limited to 100–8000 Hz and 10–2000 ms |
| `R` · `R,l,r` | reboot the wheel motors | | not sent by the driver; use `firmware/test-firmware --reboot --yes` |

## Board → computer

| Line | Rate | Goes to |
|---|---|---|
| `S` + 10 values | 20 Hz | `BoardStatus`, wheel joint states |
| `I` + 10 values | after each `S` | `sensor_msgs/Imu` |
| `M` + 15 values + 5 temperatures | after each `I`, only with an arm | `ArmStatus`, arm joint states |
| `E,l,r` | on change, every second during an error | `last_error` and `errors` of `diagnostics` |
| `F` + 5 values | on change, every second during an error, otherwise every 5 s; only with an arm | `ArmStatus::error` |
| `D,id:model,…` | every 5 s while no arm is found | not read: counted as a bad line (`x` instead of the model = no answer) |

### `S` → `BoardStatus`

All `double`, not a number until known. Without the first five values the line is a bad line.

| # | Field | Unit | Meaning |
|---|---|---|---|
| 1 | `left_position` | rad | adds up over many turns |
| 2 | `left_velocity` | rad/s | |
| 3 | `right_position` | rad | |
| 4 | `right_velocity` | rad/s | |
| 5 | `uptime_ms` | ms | since the board started |
| 6 | `left_current` | A | |
| 7 | `right_current` | A | |
| 8 | `left_temperature` | °C | |
| 9 | `right_temperature` | °C | |
| 10 | `battery_voltage` | V | |

### `I` → `sensor_msgs/Imu`

| # | Field | Unit | Meaning |
|---|---|---|---|
| 1–3 | `angular_velocity` x, y, z | rad/s | the driver subtracts the bias it tracks |
| 4–6 | `linear_acceleration` x, y, z | m/s² | |
| 7–10 | `orientation` w, x, y, z | | worked out on the board; the message has the order x, y, z, w |

The covariances stay 0.

### `M` and `F` → `ArmStatus`

Arrays of five.

| Field | Type | Unit | From |
|---|---|---|---|
| `position` | double | rad, gripper m | `M` 1, 4, 7, 10, 13; `nan` = not read yet |
| `velocity` | double | rad/s, gripper m/s | `M` 2, 5, 8, 11, 14 |
| `current` | double | A | `M` 3, 6, 9, 12, 15; the joint state `effort` |
| `temperature` | double | °C | `M` 16–20; −1 = unknown |
| `error` | int | | `F` 1–5: 0 ok, −1 no answer or not known, otherwise the sum of 1 input voltage, 4 overheating, 8 encoder, 16 electrical shock, 32 overload |
| `present` | bool (one) | | at least one of `joint1` … `joint4` has a position |

`E` uses the same error values for the two wheels.

## Service `buzzer`

`opencr_srf/buzzer.hpp`; the name is `opencr_srf::BUZZER_SERVICE`. The driver only defines it: the robot app offers the service and calls `OpenCrBaseHardware::buzzer`. There is no such message in ROS 2.

`opencr_srf/srv/Buzzer_Request`:

| Field | Type | Unit | Default |
|---|---|---|---|
| `frequency` | int32 | Hz | 2000 |
| `duration` | int32 | ms | 150 |

`opencr_srf/srv/Buzzer_Response`:

| Field | Type | Meaning |
|---|---|---|
| `success` | bool | |
| `message` | string | |

Between processes, both sides call `opencr_srf::register_buzzer_codecs()` first.
