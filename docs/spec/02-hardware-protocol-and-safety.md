# 02. 하드웨어 프로토콜 및 P0 안전 게이트 명세

- **적용 범위**: `/dev/ttyS5` 직렬 프로토콜(`AI_CR02_v1.0`), `IMU760` 프레임 파싱, 독립 브리지 실기 전환 조건, P0 안전 상태 머신, 정지거리·ToF·롤러·후진·전장 차단 계약
- **근거 표기**: `[관측]`(실기 로그·전신 직접 확인), `[사양]`(데이터시트·회로도), `[설정]`(설정 파일), `[계산]`(이론·기하 산출), `[미확인]`(벤치·현장 계측 대기)
- **계약 구현체**: [ai_cr02.py](../../src/spc_hw_bridge/spc_hw_bridge/ai_cr02.py), [safety_gate.py](../../src/spc_safety/spc_safety/safety_gate.py), [spc_params.yaml](../../config/spc_params.yaml)

---

## 1. `AI_CR02_v1.0` 직렬 프로토콜 규격 (`/dev/ttyS5`, 115200 8N1)

### 1.1 프레임 구조 및 체크섬 (`[관측]`)

```text
+------+------+-----+--------------+--------+--------+------+
| 0xA5 | 0x5A | LEN | DATA[0..N-1] | CRC_LO | CRC_HI | 0x3C |
+------+------+-----+--------------+--------+--------+------+
  1 B    1 B    1 B       N B         1 B      1 B     1 B
```

- **전체 길이**: `LEN + 6` 바이트 (`1 <= LEN <= 255`).
- **체크섬**: `CRC-16/MODBUS` (`init = 0xFFFF`, `poly = 0xA001` reflected).
- **계산 범위**: `[LEN] + DATA[0..N-1]` (`frame[2:-3]`). 헤더(`A5 5A`)와 테일(`3C`)은 제외한다.
- **바이트 순서**: `CRC_LO`, `CRC_HI` 순의 **Little-Endian**. ToF 거리 페이로드 `DATA[0..1]`은 **Big-Endian `uint16`**(단위 `mm`)다.

### 1.2 명령 및 응답 오피코드 표

| Opcode | 방향 | `LEN` | 실측 예시 프레임 (`[관측]`) | 해석 및 검증 상태 |
|---|---|---:|---|---|
| `0x50` | TX | 2 | `A5 5A 02 50 01 2D C0 3C` | `[관측]` 모터 1 방향 설정 (`01`) |
| `0x51` | TX | 2 | `A5 5A 02 51 0E 6C 54 3C` | `[관측]` 모터 1 이산 속도 코드 (`0x0E = 14`) |
| `0x52` | TX | 2 | `A5 5A 02 52 00 ED 60 3C` | `[관측]` 모터 1 인에이블/제어 |
| `0x53` | TX | 2 | `A5 5A 02 53 01 2D 30 3C` | `[관측]` 모터 2 방향 설정 |
| `0x55` | TX | 2 | `A5 5A 02 55 00 EF 50 3C` | `[관측]` 모터 2 인에이블/제어 |
| `0x61` | TX | 1 | `A5 5A 01 61 C1 C8 3C` | `[관측]` 양측 주행 모터 정지(`MOTORS_STOP`) |
| `0x64` | TX | 2 | `A5 5A 02 64 01 3B 00 3C` / `A5 5A 02 64 00 FA C0 3C` | 롤러 전원 인가(`01`) 및 차단(`00`). 진단문은 `BDC Enable: 1` 또는 `BDC Enable: 0`이다. |
| `0x65` | TX | 2 | `A5 5A 02 65 00 00 00 3C` *(제조사 로그)* | `[관측]` 롤러 회전 단계. 10단은 `65 0A`이며 진단문에 `PPM: 10`과 `CCR=16`이 표시된다. `65 00`은 전원을 끄고 관성 정지한다. `02 65 00`의 `CRC-16/MODBUS`는 `0x50FB`(리틀 엔디언 와이어 **`FB 50`**)이나 제조사 로그상 `00 00` 자리표시 송신이 관측되었다. `spc_hw_bridge`는 항상 유효 CRC(`A5 5A 02 65 00 FB 50 3C`)를 송신하고 벤치에서 MCU 수락 및 롤러 정지를 확인하며, CRC 포함 MCU 응답 유무(`[미확인]`)를 함께 검증한다. |
| `0x66` / `0x67` | TX | 1 | `A5 5A 01 66 80 0A 3C` / `... 67 41 CA 3C` | `[관측]` 하류 드라이버 상태 질의(`bus 4` / `bus 5`) |
| `0x70` | TX / RX | 1 / 2 | TX `A5 5A 01 70 01 C4 3C` → RX `A5 5A 02 00 48 D0 36 3C` | `[관측]` **`TOF2`(좌측 하향) 단일 채널 질의** → `0x0048 = 72 mm` |
| `0x71` | TX / RX | 1 / 2 | TX `A5 5A 01 71 C0 04 3C` → RX `A5 5A 02 00 7F 91 E0 3C` | `[관측]` **`TOF3`(우측 하향) 단일 채널 질의** → `0x007F = 127 mm` |
| `0x72` | TX / RX | 1 / 2 | TX `A5 5A 01 72 80 05 3C` → RX `A5 5A 02 00 62 51 E9 3C` | `[관측]` **`TOF4`(전방 하향) 단일 채널 질의** → `0x0062 = 98 mm`. 4채널 일괄 질의(`tof_all_query`)가 아님에 유의한다. |
| `0xFF` / `0x00` | TX | 1 | 로그상 `command: 255` / `0` | `[관측]` 파킹 브레이크 명령. 텔레메트리상 `physical_brake_confirmed: false`이며 무전원 유지 증거가 아니다. |
| `0x69` | TX / RX | 1 / 2 | `00 70` = 112 mm | 후방 수평 `TOF1` 단일 질의. 도킹 상태에서 진단문 `TOF1: 112 mm` 및 거리 프레임 일치 확인. |
| 일괄 ToF | TX | - | - | 4채널 일괄 질의(`tof_all_query`) 지원 여부는 벤치 Stage 1B에서 확정한다. |

### 1.3 스트림 재동기화 규약 (`AiCr02StreamParser`)

- MCU RX 스트림에는 바이너리 응답 외에 ASCII 진단 텍스트(`Motor Stop`, `RX flag, len=1, cmd=0x61`)가 혼재한다(`[관측]`).
- 파서(`src/spc_hw_bridge/spc_hw_bridge/ai_cr02.py`)는 다음 규칙을 강제한다.
  1. `0xA5 0x5A` 이전 바이트와 개행 단위 ASCII 줄은 `text_lines`로 분리하고 청크 경계에 걸친 단독 `0xA5`는 보존한다.
  2. `LEN == 0`이거나 `LEN + 6`번째 바이트가 `0x3C`가 아니면 `framing_errors`를 증가시키고 `1 B`만 소비해 내부 헤더로 재동기화한다.
  3. 테일이 `0x3C`여도 `CRC-16/MODBUS`가 불일치하면 `crc_errors`를 증가시키고 프레임을 폐기하며 상위 안전 계층에 알린다. 손상 프레임으로 어떠한 구동 상태도 갱신하지 않는다.
     선언 길이가 다음 프레임을 덮은 경우, 내부 헤더 직전에 테일이 있고 거기까지의 실제 길이로 계산한 CRC가 앞 프레임의 와이어 CRC와 일치할 때만 해당 헤더에서 검사를 재개한다. 앞 프레임은 폐기한다.
  4. 선언 길이를 채울 때까지는 페이로드 안의 헤더를 별도 프레임으로 해석하지 않는다. EOF·연결 종료 시 `end_of_stream()`으로 미완성 프레임과 진단 줄 조각을 버린다. 반환값은 폐기된 프레임 후보의 바이트 수다.

---

## 2. `IMU760`, `VL53L0X` 및 `/dev/ttyS5` 스케줄링 규격

### 2.1 `IMU760` (`[사양/관측]`)

- 장치 `/dev/imu760` (USB-FTDI), 기본 `460800 bps`, 기존 시스템 실측 수집률 약 `100 Hz`. 기존 시스템은 장착 보정(`/userdata/sc_robot/c1/imu_mount.json`)을 적용했다. 독립 수집기는 [센서 고유 FLU 좌표계](01-system-interfaces.md)로 발행하며 장착 보정은 실측 TF에서 적용한다.
- 프레임 헤더 `0x59 0x53`, 리틀 엔디언, `TID`(2 B)부터 메시지 끝까지 `CK1`/`CK2` 누적합 검증: `CK1 += b`, `CK2 += CK1` (8비트 모듈로).
- 주요 페이로드 ID: `0x10` 가속도(`1e-6 m/s²`), `0x20` 각속도(`1e-6 deg/s`), `0x40` 오일러각(`1e-6 deg`), `0x41` 쿼터니언(`1e-6`), `0x51`/`0x52` 샘플·준비 타임스탬프(`us`).

### 2.2 `/dev/ttyS5` 직렬 스케줄링 및 독립 브리지 전환 조건

- `115200 8N1`에서 `N`바이트 왕복 순수 전송 시간은 `0.0868 × N ms`이나, 실측 ToF 질의 왕복에는 **`76–94 ms`**가 소요되었고 `DRIVER_QUERY` 대기(`read_deferred_until_driver_reply`)로 **`838.3 ms` 공백**이 발생했다(`[관측]`).
- 단일 비차단 직렬 스케줄러 우선순위:
  1. **최우선**: 정지 요청은 대기 중인 주행 명령보다 먼저 처리한다. `0x61`(`MOTORS_STOP`)의 실동작과 제동력 인계를 벤치에서 확인한 후 정지 시퀀스에 사용한다. 독립 E-Stop 제동 회로는 직렬 송신·응답을 기다리지 않는다.
  2. **예약 슬롯**: 유효 주행 명령(`0x50`–`0x55`) 갱신.
  3. **ToF 폴링**: `tof_all_query`가 지원되고 `<= 94 ms`로 전 채널이 갱신되면 `125 ms` 주기 후보를 적용한다. `0x70`/`0x71`/`0x72` 단일 채널 순차 질의만 지원되는 펌웨어에서는 3–4채널 합산 `228–376 ms`가 소요되어 `125 ms`–`250 ms` 마감을 충족하지 못하므로, MCU push 전환·펌웨어 일괄 질의 추가·버스 분리 전에는 저속/정지거리 예산 검증 또는 **NO-GO**로 판정한다.
  4. **최저 순위**: `DRIVER_QUERY`(`0x66`/`0x67`)는 최악 응답시간 + 안전 여유가 다음 ToF 마감 안에 들 때만(미확인 시 **정지 중에만**) 실행한다.
- **독립 브리지 실기 전환 조건**
  - 기존 어댑터·웹·API와 연결하지 않는다. 제조사 서비스의 자동 시작 차단과 장치 FD 해제를 확인하고, 독립 브리지에서 원시 취득시각·단독 명령권·브레이크 체결 피드백·갱신 주기를 입증한다. Stage 0 센서 수집기는 `/dev/ttyS5`를 열지 않는다. 실제 MCU 질의는 Stage 1의 격리 시험대에서 검증한다.
  - `2B`(`spc_hw_bridge` 단독 제어)는 (1) 손상/텍스트 혼입/재동기화 재생 시 의도치 않은 출력 `0건`, (2) `UART4/5`(STM32 하류 RS-485) 인코더 `100:1` vs `50:1`·`0.41/0.42 m` 윤거 10회전 × 양방향 × 3회 `<= 1%` 반복성, (3) `0x60`/`0x61`/`500 ms` 워치독 및 롤러 독립 차단, (4) 30분 스트레스 누락·구세션 수락 `0건`을 모두 통과해야 실기 `autonomy`를 허가한다.

---

## 3. P0 안전 게이트 상태 머신 및 명령 무결성 (`SafetyGate`)

구현체 `src/spc_safety/spc_safety/safety_gate.py`는 다음 계약을 집행한다.

### 3.1 모드 및 상태 전이

| 조건 | `SafetyGate` 동작 |
|---|---|
| `mode != AUTONOMY` (`vendor` / `shadow`) | `run_self_test`, `arm` 거부. `arbitrate()`는 항상 `motion_allowed=false`, `roller_enable=false`, `left_code=0`, `right_code=0` 반환. |
| `DISARMED -> SELF_TEST` | `p0_drive_ready()` 통과(4종 P0 검증 플래그 `true`, `derived_tof_deadline_ms > 0`, `flat_ground_test == false`, `ground_beyond_panel_supported == false`) + 하향 3채널 모두 설정된 상태에서 `seq`와 `acq_monotonic_ns`가 단조 증가하는 ToF 세트 수신 시 전이. |
| `SELF_TEST -> ARMED` | `seq`·`acq_monotonic_ns`가 매 단계 갱신된 연속 `required_consecutive_tof_sets == 3` 세트 정상, `is_live_snapshot == true`, `0 <= snapshot_age_ms <= min(250, derived_tof_deadline_ms)`, `operator_confirmed == true` 모두 필요. 동일 표본 재발행은 카운트를 증가시키지 않는다. |
| `ARMED -> FAULT_LATCHED` | 아래 고장 중 하나라도 발생하거나(`P0_PREREQUISITE_LOST` 포함) 명령 검증 실패 시 즉시 잠금(최초 고장 코드·사유 보존). 자동 복귀 없음. |
| `FAULT_LATCHED -> DISARMED` | `reset_latch(fault_cleared=True, operator_confirmed=True)`만 허용. `session_id`를 회전(증가)시키고 `last_cmd_seq=0`, `consecutive_tof_sets=0`으로 초기화한 뒤 새 `SELF_TEST`부터 재개한다(직전 ToF 워터마크는 유지해 과거 표본 재사용을 차단). |

### 3.2 `arbitrate()` 고장 래치 코드 및 롤러·후진 제어

| 코드 | 사유 (`first_fault_reason`) | 발생 조건 |
|---:|---|---|
| `101` | `TOF_MISSING_SET` | `ARMED` 상태에서 ToF 세트 누락 |
| `102` | `TOF_MISSING:*` / `TOF_INVALID:*` / `TOF_STALE:*` / `TOF_STUCK:*` / `TOF_REGRESSION:*` / `TOF_OUT_OF_WINDOW:*` / `TOF_DEADLINE_UNVERIFIED` | `tof2_left`·`tof3_right`·`tof4_front` 중 누락, `status != OK`, `age > min(250 ms, derived_tof_deadline_ms)`, `seq`/시각 역전·고착, 창 이탈(예: `276 mm`) |
| `103` | `P0_PREREQUISITE_LOST` | 무장 중 P0 필수 조건 또는 `derived_tof_deadline_ms > 0`이 해제됨 |
| `201` | `CMD_MISSING` | 제어 후보 미수신 |
| `202` | `EMERGENCY_STOP` | `emergency_stop == true` 또는 `source == "safety_stop"` |
| `203` | `SESSION_MISMATCH` | `cmd.session_id != current_session_id` (`0` 또는 회전 전 구세션 포함) |
| `204` | `NON_MONOTONIC_SEQ` | `cmd.seq <= last_cmd_seq` |
| `205` | `COMMAND_TTL_EXPIRED` | `ttl_ms <= 0`, `ttl_ms > 100`, 미래 시각(`stamp > now`), `now - stamp > ttl_ms` |
| `206` | `REVERSE_FORBIDDEN` | 후진(`linear_x_mps < 0` 또는 어느 한쪽이라도 음수 코드)인데 양수 스텝·잔여 예산·후방 낙차 보호·브리지 및 가이드 승인 중 하나라도 누락 |
| `207` | `INVALID_SOURCE` | `source`가 `"control"` 또는 `"docking"`이 아님 |
| `208` | `NONFINITE_COMMAND` | `linear_x_mps` 또는 `angular_z_rps`가 `NaN`/`Inf` |
| `209` | `INVALID_DRIVE_CODE` | `left_code`/`right_code`가 `0` 또는 절댓값 `12–19` 범위 밖(예: `32767`) |
| `210` | `ZERO_VEL_NONZERO_CODE` | `linear_x_mps == 0` 및 `angular_z_rps == 0`인데 구동 코드가 `0`이 아님 |
| `211` | `DOCK_ENTRY_NOT_PERMITTED` | `source == "docking"`이나 실시간 `dock_entry_permitted`가 `false` |

- **롤러 기본 OFF 규칙**: `roller_allowed`는 `source == "control"` AND `linear_x_mps > 0` AND `not is_reverse` AND `(left_code != 0 or right_code != 0)`일 때만 `true`다. 부팅, 정지, 코드 `0/0`, 도킹(`"docking"`), 후진, 고장, 통신 상실 시 무조건 `roller_enable = false`로 강제한다.
- **세로 시험 경로**에서 두 트랙에 전진 명령을 보낸 직후 오르막·내리막 청소 구간마다 한 번씩 `64 01` → `65 0A`를 보낸다. 구간 정지 시 `61` → `65 00` → `64 00`을 보낸다. 청소 단계나 전원 차단 응답이 누락되면 경고를 기록하고 주행을 계속한다. 직렬 통신 오류와 안전 정지 조건은 그대로 적용한다. JSONL의 `roller_level_cmd`는 명령 단계이며 실제 회전 여부는 별도로 측정한다.
- **후진 예산 소모** — 승인된 후진 스텝(`reverse_step_mm > 0`)을 잔여 예산에서 차감한다. 잔여 예산을 넘는 요청이나 소진 후 다음 후진 요청은 `REVERSE_FORBIDDEN`으로 잠근다.

### 3.3 격리 재생의 추가 중재 조건

[Supervisor](../../src/spc_safety/spc_safety/supervisor.py)는 50 ms 주기와 100 ms 수신 한계를 검사한다. 기동·리셋에는 물리 브레이크 체결과 롤러 정지 확인이 필요하다. 입력 소실, 측위 무결성 실패, 소프트 지오펜스 이탈, 복수 후보, 소유자 불일치, 도킹 속력 초과, 예기치 않은 롤러 회전을 검출하면 최초 원인을 유지한다. 일시적인 통신 복구로 래치가 풀리지 않는다.

명시적 무장 해제는 고장 래치를 지우지 않는다. 정상 해제와 수동 리셋은 각각 세션을 갱신하며, 새 연속 표본과 수동 확인을 다시 요구한다. [ROS 2 격리 서비스 시험](../OFFLINE_TESTS.md)은 이 상태 전이를 모의 입력으로 검사한다.

---

## 4. 정지거리 `D`, ToF `276 mm` 바닥 오인, `30–50 mm` 틈 계약

### 4.1 최악 정지거리 식 및 부등식 (`[계산]`)

```text
v_peak = v + a * T
D = v * T + 0.5 * a * T^2 + (v_peak^2) / (2 * b)
```

- 기준 예시(`a = 3.355 m/s²`, `b = 1.0 m/s²`): `v = 0.015 m/s`, `T = 0.050 s`에서 `D = 21.64 mm`, `1.5 * D = 32.46 mm`로 설정상 측방 돌출 `30 mm`를 초과한다.
- 허용 조건: `b > 0`이고 `L > 1.5 * max(D, disp_meas) + measurement_error + hold_margin`을 만족해야만 운행을 허가한다(`is_stopping_margin_sufficient`). `b <= 0`이면 즉시 NO-GO(`math.inf`)다.

### 4.2 ToF 창, 저상 낙차, 도크 틈 안전 조건

- **바닥 `276 mm` 오인 차단**: 하단 바닥 낙차(`약 200 mm`) + 센서 높이(`76 mm`) = `276 mm`를 정상 패널로 오인하지 않도록 `config/spc_params.yaml`의 잠정 상한은 `tof2_left: 150 mm`, `tof3_right: 180 mm`, `tof4_front: 165 mm`로 모두 `276 mm` 미만으로 제한한다(`calibrated: false`).
- **실제 마감**: `250 ms`는 진단 상한일 뿐이며, 운행 중 실제 ToF 허용 마감은 정지거리 역산에서 도출한 `min(250 ms, T_allow - other_delays)`를 양수(`derived_tof_deadline_ms > 0`)로 확정한 뒤 사용한다(음수 또는 미도출 시 `ARM` 금지). 광학 한계에 대비한 독립 접촉식 선행 차단 경로를 병행한다.
- **`30–50 mm` 도크 틈**: `76 / 119 / 98 mm` 높이에서 `VL53L0X` `25°` 원뿔 지름은 `34 / 53 / 43 mm`로 틈 폭과 겹친다. 시간·위치 기반 ToF 마스킹은 금지하며, 하중 정격이 입증된 연속 브리지판 + 측면 포획 + 후방 검출을 사선/모서리 시험으로 통과한 뒤에만 진입을 허용한다.

---

## 5. 전장·BMS·회생제동 및 무전원 정지 유지 게이트

**통전 중 통상 정지.** 양쪽 주행 모터의 제동 토크로 감속하고, 정지 뒤에는 통전 상태에서 유지 토크로 차체 위치를 유지하는 방식을 검증한다. 기계식 브레이크의 실제 장착 여부와 MCU를 통한 영속도 유지 모드 호출 방법은 미확인이다. `0x61`의 정지 응답이나 속도 코드 0만으로 유지 토크 발생을 판정할 수 없다. [FOC MINI V4 설명서](../../references/datasheets/OIDelec_FOC_MINI_V4_Motor_Driver.pdf)의 회생제동 기능과 별도로, 현장 드라이버의 정지 후 전류와 실제 차체 변위를 계측한다.

**경사면 비상정지 요구사항.** E-Stop 입력은 주행 명령을 즉시 차단하고 독립 안전 회로에서 제동을 개시해야 한다. 전기 제동에 의존하는 구간은 정지까지 제동력을 유지하고, 정지 후 기계식 유지 브레이크가 하중을 인계한 뒤 구동 토크를 제거한다. 정지 도중 전원이나 제어기를 잃어도 해당 속도·하중에서 작동할 수 있는 독립 장치가 차체를 안전 거리 안에서 멈추고 유지해야 한다. 유지 전용 브레이크의 동적 제동 능력은 별도 정격과 시험으로 확인한다. 판정 기준은 외부 기준으로 측정한 차체의 정지거리와 정지 후 변위다.

1. **배터리 BMS 및 회생 클램프**: 6S `22.2 V 16,000 mAh` 팩 내부 BMS 부재와 FOC MINI 회생제동 전압 상승 위험이 해소되기 전까지 무인 자동충전을 금지한다. 유자격 전장 담당자가 **보호 시험전원·전자부하**로 만충 차단 + 비상 하강 제동 시 DC 버스 피크·열·에너지 정격 여유를 입증해야 하며, 무보호 실배터리로 고장을 유발하지 않는다. 충전 접점 양측은 물리 절연 및 `0 V` 이중 확인 전 접촉을 금지한다.
2. **무전원 정지 유지**: `0xFF`/`0x00` 명령이나 FOC 통전 유지, `100:1` 감속비는 무전원 정지 유지를 입증하지 못한다. 저상 경사 복제대 + 이중 포획/테더 환경에서 완전 정전 `max(10분, 최대 회수시간)` 동안 누적 변위 `<= 2 mm` · 지속 크리프 `0`을 달성해야 한다.
3. **고장 주입 30회 기준**: 최대 하중·최대 경사·허용 최악 표면에서 편제동, SBC/MCU 정지, 정전, ToF 가림/오인, E-Stop을 각 **30회 이상** 주입해 미검출·침범·자동 재출발 `0회`를 통과해야 한다.
