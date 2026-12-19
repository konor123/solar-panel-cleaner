# 01. 시스템 인터페이스 명세

- **적용 범위**: ROS 2 Humble 워크스페이스, 3모드 권한 분리, 9개 패키지 경계, REP-105 좌표계, 토픽·서비스·QoS, `spc_interfaces` 및 안전 기본 파라미터
- **근거**: [HARDWARE_AND_SYSTEM_AUDIT.md](../HARDWARE_AND_SYSTEM_AUDIT.md), [PLAN.md](../PLAN.md) §3
- **불변 원칙**: `spc_hw_bridge`만 하드웨어와 센서를 소유하고, `spc_safety`만 명령을 중재하며, `spc_control`과 `spc_docking`은 동시에 후보 명령을 생성하지 않는다.

## 1. 워크스페이스 격리 및 3모드 전환 규약

### 1.1 배포·통신 경계

| 항목 | 계약 |
|---|---|
| 기존 런타임 | `/opt/sc_robot`은 읽기 전용으로 보존한다. 신규 패키지, 설정, 런치가 기존 실행 파일을 덮어쓰거나 패치하지 않는다. |
| 격리 워크스페이스 | 모든 신규 ROS 2 패키지와 런치는 `/userdata/solar_panel_cleaner_ws`에 배포한다. |
| ROS 도메인 | `ROS_DOMAIN_ID=42`. 도메인 분리는 통신 구분 수단이며 하드웨어 접근 제어를 대신하지 않는다. |
| RMW | `rmw_fastrtps_cpp`. 발행자와 구독자의 reliability·durability·deadline을 기동 시 대조한다. |
| 하드웨어 권한 | 모드별 프로세스·FD·서비스 소유권을 상호 배타적으로 유지한다. 두 모드가 같은 장치나 명령 토픽을 동시에 소유하면 기동을 거부한다. |

### 1.2 모드별 권한

| 모드 | 용도 | 허용 | 금지 및 전이 |
|---|---|---|---|
| `vendor` | 호환용 선택값 | 신규 노드 없이 종료 | 기존 서비스 시작·복원과 자동 복귀를 금지한다. |
| `shadow` (**기본값**) | 읽기 전용 관측·오프라인 검증 | 독립 수집기 또는 격리 재생기의 센서 토픽 구독, 비전·EKF·제어 후보 계산, 격리 로그·rosbag 기록 | 구동 명령 토픽 발행, 서비스 호출, `/dev/ttyS5` 및 UVC 장치 재개방 금지. 후보는 실시간 제어 토픽이 아닌 격리 기록에만 남긴다. |
| `autonomy` | 검증된 자율 운용 | 단일 하드웨어 소유권, 실시간 후보 명령, 안전 중재, 수동 `ARM` | 5단계 진입 절차와 안전 사전조건을 모두 통과해야 한다. 이상 시 `FAULT_LATCHED`로 잠그고 수동 복구만 허용하며 `vendor`로 자동 복귀하지 않는다. |

제조사 코어·API·웹·온디맨드 서비스를 실행 의존성에서 제외한다. 원본과 백업은 수동 복구용으로만 보존한다. 기존 명령 경로를 다시 감지하면 신규 장치 소유권 획득을 중단한다.

**Stage 0 센서 수집 계약** — `spc_hw_bridge`에 비구동 시험 전용 실행 파일을 둔다. 트랙·롤러 전원 차단과 차체 고정 후 카메라 2대와 IMU만 독점한다. §4.1의 세 센서 토픽을 발행하고 MCU 포트는 열지 않는다. 명령 송수신, 안전 서비스 호출, 롤러·충전 출력을 금지한다. 이 실행 파일은 별도로 기동하며 `shadow` 런치는 장치를 열지 않는다. 실물 수집과 같은 토픽의 기록 재생을 병행하지 않는다. 수집 종료 후 FD 해제를 확인해야 다음 소유자가 장치를 열 수 있다.

수집기는 전방 `/dev/video49`와 후방 `/dev/video47`의 장치 종류·카메라 이름을 확인하고 각각 `front_cam`, `rear_cam`으로 발행한다. 두 스트림은 독립적이다. `sync`는 기존 후방 토픽 이름의 일부이며 양안 하드웨어 동기를 뜻하지 않는다. 카메라 헤더에는 V4L2 단조시계의 노출 시작 시각(SOE)을 시스템 시각으로 변환해 넣는다. 드라이버가 EOF 또는 출처 미상 시각을 반환하면 수집을 중단한다. [V4L2 타임스탬프 정의](https://www.kernel.org/doc/html/latest/userspace-api/media/v4l/buffer.html)

IMU는 USB 직렬 별칭을 읽기 전용으로 열고 센서 설정 명령을 보내지 않는다. 체크섬이 유효하고 가속도·각속도가 함께 있는 표본만 발행한다. 두 벡터는 센서 고유 FLU 축에서 각각 `m/s²`, `rad/s`이며 차체 장착 변환은 별도 TF에서 적용한다. 자세 기준을 실측하기 전까지 `orientation_covariance[0] = -1`이다. 장치 샘플 카운터(`0x51`, µs)가 있으면 호스트 수신 시각에 맞춰 센서의 표본 간격을 보존한다. 없으면 해당 읽기 완료 시각을 쓰고 시각 출처를 로그에 기록한다. 호스트 시각 정렬 과정에서 이전 발행 표본과 겹치는 장치 표본은 폐기하고 경고한다. USB 전달 지연과 양안·IMU 간 시각 오차는 현장에서 계측한다.

### 1.3 `autonomy` 진입 5단계

| 순서 | 필수 조건 | 통과 판정 |
|---|---|---|
| 1 | 정지·물리 구속·`DISARMED` 확인 | 차량이 정지하고 물리적으로 구속되어 있으며 `SafetyState.state == STATE_DISARMED`, `motion_allowed == false`이다. |
| 2 | 기존 소유자 종료 및 재시작 차단 | 비구동 수집기·재생기·기존 제어 서비스와 자식 프로세스가 모두 종료되고 systemd `Restart`를 포함한 자동 재시작 경로가 차단된다. 잔존 프로세스나 열린 장치 FD가 있으면 중단한다. |
| 3 | 장치 독점 열기 | `spc_hw_bridge`만 `/dev/ttyS5`, `/dev/video49`, `/dev/video47`, `/dev/imu760`을 연다. 다른 프로세스의 동일 장치 FD, 중복 UVC 스트림, 직렬 포트 공유가 없어야 한다. |
| 4 | 새 세션 `SELF_TEST` | 진입마다 새 `session_id`를 발급한다. `TOF2`–`TOF4`의 실제 취득 시각·채널 `seq`가 유효한 연속 3세트와 안전 검증 플래그를 확인하고, 하드웨어 상태·TF·QoS·명령 무결성 자체 점검을 통과한다. 하나라도 실패하면 `STATE_SELF_TEST`에서 `ARM`으로 진행하지 않는다. |
| 5 | 운용자 수동 `ARM` | 최신 라이브 `SELF_TEST` 상태와 현재 `session_id`로 `/spc/set_arm_state`를 호출한다. 운용자가 `arm=true`, `operator_confirmed=true`를 명시해야 하며, 래치 스냅샷·구세션·통신 복구 직후 상태로는 무장하지 않는다. |

공통 주행 자체 점검은 `real_drop_protection_verified`, `unpowered_hold_verified`, `bms_regen_verified`, `stop_margin_verified`가 모두 `true`여야 통과한다. `flat_ground_test`와 `ground_beyond_panel_supported`는 `false`여야 한다. 자율 후진은 추가로 `rear_drop_protection_verified == true`와 승인된 `reverse_budget_mm > 0`가 필요하고, 도크 틈 진입은 `bridge_and_guides_verified == true`를 요구한다. 기본 파라미터는 이 조건을 모두 충족하지 못하므로 기본 상태에서 `ARM`은 거부된다.

### 1.4 상태 및 세션 불변조건

```text
DISARMED ──자체 점검 시작──▶ SELF_TEST ──운용자 수동 ARM──▶ ARMED
    ▲                           │                            │
    │                           └──────── 실패/해제 ─────────┤
    │                                                        ▼
    └────── 수동 리셋 + 원인 제거 + 재 SELF_TEST ────── FAULT_LATCHED
```

- `FAULT_LATCHED` 진입 시 `motion_allowed=false`, `roller_allowed=false`, `reverse_allowed=false`로 고정하고 첫 고장 코드와 사유를 유지한다.
- 래치 해제는 `/spc/reset_safety_latch`만 사용한다. 해제 결과는 `DISARMED`이며 자동 재무장하지 않는다.
- 모든 명령은 `session_id`와 단조 증가 `seq`를 가진다. 수신자는 구세션, 역순·중복 `seq`, 단조시각 기준 `TTL` 초과 명령을 거부한다.
- `SafetyState.is_live_snapshot == false`인 transient-local 표본은 상태 표시용이며 `ARM` 근거가 될 수 없다.
- 물리 비상정지와 독립 하드웨어 차단 경로는 소프트웨어 상태와 무관하게 항상 우선한다.

## 2. ROS 2 Humble 9개 패키지 책임 및 상호 배타 경계

| 패키지 | 입력 | 출력·제공 인터페이스 | 단일 소유권 및 금지 경계 |
|---|---|---|---|
| `spc_interfaces` | 없음 | `SafetyState`, `DriveCommand`, `TofArray`, `GridObservation`, `LocalizationHealth`, `DockingStatus`, `HardwareStatus`, `SetArmState`, `ResetSafetyLatch` | 메시지·서비스 스키마의 유일한 정의처다. 런타임 노드, 하드웨어 권한, 안전 정책을 갖지 않는다. |
| `spc_hw_bridge` | `/spc/cmd_safe`, 보정·장치 파라미터 | `/camera/cam1/image_raw`, `/camera/sync/cam2/image_raw`, `/imu/data`, `/spc/tof_array`, `/spc/hw_status` | **유일한 하드웨어 기록자이자 센서 소유자**다. 직렬·V4L2·IMU 장치를 독점하고 실제 구동·롤러·브레이크 출력을 수행한다. 다른 패키지의 직접 장치 접근과 `/spc/cmd_candidate` 구독을 금지한다. |
| `spc_safety` | `/spc/cmd_candidate`, `/spc/tof_array`, `/spc/hw_status`, `/spc/localization_health`, 도킹·모드·물리 안전 입력 | `/spc/cmd_safe`, `/spc/safety_state`, 두 안전 서비스 | **유일한 명령 중재자이자 래치 집행자**다. 다중 채널 감시, 소프트 지오펜스, 후보 명령 TTL·세션·속도 검증을 수행한다. 하드웨어 장치를 직접 열지 않고 `spc_hw_bridge`에만 안전 명령을 보낸다. |
| `spc_vision` | 전·후방 영상, 카메라 보정 파라미터 | `/spc/grid_observation`, 후방 태그·지지면 관측, P3 외곽 관측 | 전방 셀/이음매와 후방 도킹 관측을 독립 생성한다. 위치 추정기나 명령 중재기를 겸하지 않으며 장치 재개방·구동 출력을 금지한다. |
| `spc_localization` | `/spc/grid_observation`, `/imu/data`, 휠 오도메트리, VO 관측 | `/spc/localization_health`, 패널 평면 pose·twist, localization TF | 5상태 EKF와 `E < 80 mm` 무결성 게이트의 단일 소유자다. VO는 이상 감시에만 사용하고 무결성 게이트를 우회해 융합하지 않는다. |
| `spc_control` | `/spc/safety_state`, 위치 추정·격자 관측, ToF 여유, 승인 지도 | `source=SOURCE_CONTROL`인 `/spc/cmd_candidate` | 수평 커버리지, `+Y` 차선 이동 가드, 도크 회피, 이산 코드 LUT 후보를 생성한다. `/spc/cmd_safe` 발행, 서비스 호출, 직접 하드웨어 기록을 금지한다. |
| `spc_docking` | 후방 태그·`TOF1`, `/spc/safety_state`, 포획·브리지 상태 | `source=SOURCE_DOCKING`인 `/spc/cmd_candidate`, `/spc/docking/status` | P2 수평 후진 정렬·포획 후보의 단일 생성자다. `spc_control`과 상호 배타적이며 직접 하드웨어 기록을 금지한다. |
| `spc_mapping` | 승인 지도, `/spc/localization_health`, 안전 상태, 다중 시점 외곽 관측 | 후보 `OccupancyGrid`, 후보 경계 다각형 | P3 후보 지도만 생성한다. 기존 안전 경계와의 교집합만 산출하며 승인된 `/spc/panel_map`을 직접 갱신하거나 안전 영역을 확대하지 않는다. |
| `spc_bringup` | `config/spc_params.yaml`, 모드 선택, 장치·프로세스 상태 | 3모드 런치, 파라미터 검증, 정적 TF, 승인 `/spc/panel_map` 배포 | 모드·기동 검증의 단일 진입점이다. 각 TF 엣지의 발행자를 하나만 활성화하고 `/tf`·`/tf_static` 중복을 거부한다. 주행·안전 판단 로직을 갖지 않는다. |

### 2.1 후보 명령 상호 배타 규약

- 유효 후보 생성자는 `spc_control` 또는 `spc_docking` 중 하나뿐이다. 전환은 정지 확인과 `spc_safety`의 소스 전환 승인을 거친다.
- `spc_safety`는 한 주기에 하나의 소스만 중재한다. 두 소스가 동시에 유효 후보를 내거나 `source`가 송신자와 일치하지 않으면 중재하지 않고 정지·래치한다.
- `SOURCE_NONE`과 `SOURCE_SAFETY_STOP`은 일반 주행 후보에 사용할 수 없다. `SOURCE_SAFETY_STOP`은 `spc_safety` 전용이다.
- `spc_hw_bridge`는 `/spc/cmd_safe`만 구동 입력으로 받는다. 다른 노드의 직접 직렬 명령, `/cmd_vel` 우회, 롤러 직접 제어는 허용하지 않는다.

## 3. 좌표계: REP-105 패널 정렬 프레임

`panel_map`은 중력 수직인 일반 `map`이 아니라 **경사진 태양광 패널 평면에 정렬된 전용 프레임**이다. 패널 경사 변환은 정적 경사 파라미터로 분리하며, 중력 성분을 `panel_map`의 `Z`축에 직접 투영하지 않는다.

### 3.1 TF 트리 및 발행 권한

```text
panel_map
└── panel_odom
    └── base_link
        ├── front_cam
        ├── rear_cam
        ├── imu760
        ├── tof1
        ├── tof2
        ├── tof3
        ├── tof4
        └── roller_brush
```

| TF 엣지 | 단일 발행 원천 | 규칙 |
|---|---|---|
| `panel_map -> panel_odom` | `spc_localization` | 승인 지도 기준 패널 평면 위치 보정만 반영한다. |
| `panel_odom -> base_link` | `spc_localization` | 국소 연속 오도메트리를 발행하며, 셀 점프 보정은 `panel_map -> panel_odom`에서만 수행한다. |
| `base_link -> {센서·롤러 프레임}` | `spc_bringup`의 정적 TF 구성 | 줄자·캘리브레이션으로 확정한 강체 변환만 배포한다. 중복 정적 발행자를 금지한다. |

`spc_bringup`은 런치 시 프레임별 부모가 하나인지, 동적·정적 발행자가 중복되지 않는지 검사한다. `shadow`의 후보 TF는 실시간 주행 TF 트리에 섞지 않는다.

### 3.2 축·원점·초기 자세

| 항목 | 정의 |
|---|---|
| `+X` | 패널 경사 횡방향 우측, 도크 방향. 좌측 이동은 `x` 감소다. |
| `+Y` | 패널 경사 상향(upslope)이다. |
| `+Z` | 패널 유리면의 외향 법선이다. |
| 원점 `(0, 0)` | 도크 정상 포획 상태에서 `base_link`를 패널 평면에 투영한 기준점이다. |
| 초기 자세 | 도크 출발 시 좌향 `yaw = pi` (`180°`)다. |
| 보조 기준 | `dock_face`와 패널 4꼭짓점은 별도 측량 강체 변환과 다각형으로 등록하며, 임의의 중력 수직 `map` 좌표로 대체하지 않는다. |

## 4. 토픽 · 서비스 · QoS 계약

### 4.1 핵심 토픽 및 QoS

| 토픽 | 타입 | 발행 → 구독 | History / Depth | Reliability | Durability | 주기·지연·무결성 |
|---|---|---|---|---|---|---|
| `/camera/cam1/image_raw` | `sensor_msgs/msg/Image` | `spc_hw_bridge` → `spc_vision` | `KEEP_LAST(1)` | `BEST_EFFORT` | `VOLATILE` | 목표 `>= 10 Hz`, `front_cam`, 노출 시각 기준 `header.stamp` |
| `/camera/sync/cam2/image_raw` | `sensor_msgs/msg/Image` | `spc_hw_bridge` → `spc_vision` | `KEEP_LAST(1)` | `BEST_EFFORT` | `VOLATILE` | 목표 `>= 10 Hz`, `rear_cam`, 노출 시각 기준 `header.stamp` |
| `/imu/data` | `sensor_msgs/msg/Imu` | `spc_hw_bridge` → `spc_localization` | `KEEP_LAST(10)` | `BEST_EFFORT` | `VOLATILE` | 약 `100 Hz`, `imu760`, 실제 발행자 QoS 일치 검사 |
| `/spc/cmd_candidate` | `spc_interfaces/msg/DriveCommand` | `spc_control` 또는 `spc_docking` → `spc_safety` | `KEEP_LAST(1)` | `RELIABLE` | `VOLATILE` | `20 Hz`, `deadline 50 ms`, `TTL <= 100 ms`, `session_id`+단조 `seq` 필수 |
| `/spc/cmd_safe` | `spc_interfaces/msg/DriveCommand` | `spc_safety` → `spc_hw_bridge` | `KEEP_LAST(1)` | `RELIABLE` | `VOLATILE` | `20 Hz`, `deadline 50 ms`, `TTL <= 100 ms`, 구세션·지연·역순 명령 거부 |
| `/spc/tof_array` | `spc_interfaces/msg/TofArray` | `spc_hw_bridge` → `spc_safety` 등 | `KEEP_LAST(1)` | `RELIABLE` | `VOLATILE` | `deadline 50 ms`, 수신 `TTL <= 100 ms`; 채널별 실제 취득 시각과 `seq/status`로 신선도 판정 |
| `/spc/hw_status` | `spc_interfaces/msg/HardwareStatus` | `spc_hw_bridge` → `spc_safety` 등 | `KEEP_LAST(1)` | `RELIABLE` | `VOLATILE` | `deadline 50 ms`, 수신 `TTL <= 100 ms`; 명령 브레이크와 물리 체결 상태를 분리 |
| `/spc/safety_state` | `spc_interfaces/msg/SafetyState` | `spc_safety` → 전 패키지 | `KEEP_LAST(1)` | `RELIABLE` | `TRANSIENT_LOCAL` | 마지막 상태 스냅샷 제공. **래치된 스냅샷으로 `ARM` 금지**, 로컬 단조시각 타임아웃과 수동 재무장 적용 |
| `/spc/panel_map` | `nav_msgs/msg/OccupancyGrid` | `spc_bringup` → `spc_safety`, `spc_control`, `spc_mapping` | `KEEP_LAST(1)` | `RELIABLE` | `TRANSIENT_LOCAL` | 인간 측량·승인 지도만 배포. P3 후보 지도를 이 토픽에 직접 발행하지 않음 |

`deadline 50 ms`는 DDS 샘플 전달 주기 계약이고, `TTL`은 `DriveCommand.ttl_ms`와 단조시각을 사용하는 수신 측 무결성 검사다. ToF의 수신 신선도와 실제 광학 취득 신선도는 별개이며, 실제 운행 허용 마감은 진단 상한보다 정지거리 예산에서 역산한 더 짧은 값을 우선한다.

### 4.2 보조 토픽

| 토픽 | 타입 | 발행 → 구독 | QoS |
|---|---|---|---|
| `/spc/vision/front/grid_features`, `/spc/vision/rear/grid_features` | `spc_interfaces/msg/CameraGridFeatures` | `spc_vision` → 차선 유지 관측·기록 (카메라별 ROI 기준) | `KEEP_LAST(10)`, `RELIABLE`, `VOLATILE` |
| `/spc/grid_observation` | `spc_interfaces/msg/GridObservation` | `spc_vision` → `spc_localization`, `spc_control` | `KEEP_LAST(10)`, `RELIABLE`, `VOLATILE` |
| `/spc/localization_health` | `spc_interfaces/msg/LocalizationHealth` | `spc_localization` → `spc_safety`, `spc_control`, `spc_docking`, `spc_mapping` | `KEEP_LAST(10)`, `RELIABLE`, `VOLATILE` |
| `/spc/docking/status` | `spc_interfaces/msg/DockingStatus` | `spc_docking` → `spc_safety` | `KEEP_LAST(10)`, `RELIABLE`, `VOLATILE` |

### 4.3 서비스

| 서비스 | 타입 | 호출 조건 | 응답 및 부작용 |
|---|---|---|---|
| `/spc/set_arm_state` | `spc_interfaces/srv/SetArmState` | `autonomy`에서 현재 `session_id`와 운용자 확인을 포함한다. `arm=true`는 최신 라이브 `SELF_TEST` 통과 후에만 허용한다. | `accepted`, `resulting_state`, `message`를 반환한다. 거부 시 상태와 출력 권한을 바꾸지 않는다. `arm=false`는 정지·`DISARMED` 요청이며 고장 래치를 지우지 않는다. |
| `/spc/reset_safety_latch` | `spc_interfaces/srv/ResetSafetyLatch` | 고장 원인이 물리적으로 제거되고 운용자가 확인한 경우에만 호출한다. | 성공 시 `DISARMED`로만 전이한다. 자동 `ARM`, 자동 재출발, 롤러 재기동을 수행하지 않으며 새 `SELF_TEST`를 요구한다. |

`vendor`와 `shadow`는 두 서비스를 호출하지 않는다. 서비스 요청·응답 자체를 안전 승인으로 간주하지 않으며, 안전 노드의 현재 라이브 상태와 세션 일치를 최종 조건으로 사용한다.

## 5. `spc_interfaces` 메시지 · 서비스 필드 명세

### 5.1 공통 필드 규칙

- `std_msgs/Header.header.stamp`는 ROS 시간 기준 취득·생성 시각이고, `*_monotonic_ns`는 재부팅 간 비교하지 않는 로컬 단조시각이다.
- `session_id`는 `autonomy` 진입마다 갱신한다. `seq`는 세션 내에서 단조 증가하며 wrap 전 세션을 재발급한다.
- 각도 필드는 별도 표기가 없으면 radian, 거리·속도 필드는 SI 단위를 사용한다. `TofArray.range_mm`만 명시적 mm 정수형을 사용한다.
- 상태 값이 유효하지 않으면 관련 수치 필드가 남아 있어도 정상 측정으로 사용하지 않는다.

### 5.2 `SafetyState.msg`

```text
uint8 MODE_VENDOR=0
uint8 MODE_SHADOW=1
uint8 MODE_AUTONOMY=2

uint8 STATE_DISARMED=0
uint8 STATE_SELF_TEST=1
uint8 STATE_ARMED=2
uint8 STATE_FAULT_LATCHED=3
```

| 필드 | 타입 | 의미 |
|---|---|---|
| `header` | `std_msgs/Header` | 상태 발행 시각과 프레임 정보 |
| `mode` | `uint8` | `MODE_VENDOR`, `MODE_SHADOW`, `MODE_AUTONOMY` 중 하나 |
| `state` | `uint8` | `STATE_DISARMED`, `STATE_SELF_TEST`, `STATE_ARMED`, `STATE_FAULT_LATCHED` 중 하나 |
| `is_live_snapshot` | `bool` | 현재 안전 프로세스가 생성한 유효 live 상태인지 여부. `false`면 `ARM` 근거로 사용 금지 |
| `motion_allowed` | `bool` | 현재 주행 명령 허용 여부 |
| `roller_allowed` | `bool` | 현재 롤러 회전 허용 여부. 주행 허용과 독립 판정 |
| `reverse_allowed` | `bool` | 현재 자율 후진 허용 여부. 기본값은 `false` |
| `session_id` | `uint64` | 현재 autonomy 세션. `0`은 유효 세션으로 사용하지 않음 |
| `first_fault_code` | `uint32` | 최초 래치 고장 코드. 고장 없으면 `0` |
| `first_fault_reason` | `string` | 최초 고장의 기계 판독 가능한 사유 문자열 |
| `monotonic_ns` | `uint64` | 상태 생성 로컬 단조시각 |

### 5.3 `DriveCommand.msg`

```text
uint8 SOURCE_NONE=0
uint8 SOURCE_CONTROL=1
uint8 SOURCE_DOCKING=2
uint8 SOURCE_SAFETY_STOP=3
```

| 필드 | 타입 | 의미 |
|---|---|---|
| `header` | `std_msgs/Header` | 명령 생성 시각과 좌표 기준 |
| `session_id` | `uint64` | 명령이 속한 autonomy 세션 |
| `seq` | `uint64` | 세션 내 단조 명령 일련번호 |
| `stamp_monotonic_ns` | `uint64` | TTL 판정용 명령 생성 단조시각 |
| `ttl_ms` | `uint32` | 명령 유효 시간. 운용 상한은 `100 ms` |
| `source` | `uint8` | `SOURCE_NONE`, `SOURCE_CONTROL`, `SOURCE_DOCKING`, `SOURCE_SAFETY_STOP` |
| `linear_x_mps` | `float32` | `base_link` 기준 요청 전진 속도(m/s) |
| `angular_z_rps` | `float32` | `panel_map` 법선축 기준 요청 각속도(rad/s) |
| `left_code` | `int16` | 좌측 이산 구동 코드. 실제 속도 보장은 외부 LUT로만 해석 |
| `right_code` | `int16` | 우측 이산 구동 코드. 실제 속도 보장은 외부 LUT로만 해석 |
| `roller_enable` | `bool` | 롤러 요청. `roller_allowed == true` 없이는 실행 금지 |
| `emergency_stop` | `bool` | 최우선 정지 요청. 물리 비상정지나 전원 차단을 대체하지 않음 |

### 5.4 `TofArray.msg`

```text
uint8 STATUS_OK=0
uint8 STATUS_INVALID=1
uint8 STATUS_STALE=2
uint8 STATUS_STUCK=3
uint8 STATUS_OUT_OF_WINDOW=4
```

| 인덱스 | 채널 | 장착 방향 |
|---:|---|---|
| `0` | `TOF1` | 후방 수평. 후방 하향 낙하 센서가 아니다. |
| `1` | `TOF2` | 좌측 하향 |
| `2` | `TOF3` | 우측 하향 |
| `3` | `TOF4` | 전방 하향 |

| 필드 | 타입 | 의미 |
|---|---|---|
| `header` | `std_msgs/Header` | 배열 발행 시각과 프레임 정보 |
| `acq_monotonic_ns[4]` | `uint64[4]` | 채널별 실제 광학 취득 단조시각 |
| `channel_seq[4]` | `uint32[4]` | 채널별 단조 측정 일련번호. 누락·고착 판정에 사용 |
| `range_mm[4]` | `uint16[4]` | 채널별 원시 거리(mm). 해당 `status`가 `STATUS_OK`일 때만 유효 |
| `status[4]` | `uint8[4]` | `STATUS_OK`, `STATUS_INVALID`, `STATUS_STALE`, `STATUS_STUCK`, `STATUS_OUT_OF_WINDOW` |
| `all_downward_valid` | `bool` | 인덱스 `1`–`3`의 하향 3채널이 현재 세트에서 모두 유효한지 여부. `TOF1`은 포함하지 않음 |

### 5.5 `GridObservation.msg`

| 필드 | 타입 | 의미 |
|---|---|---|
| `header` | `std_msgs/Header` | 관측 발행 시각과 `panel_map` 기준 정보 |
| `exposure_monotonic_ns` | `uint64` | 카메라 노출 단조시각. EKF 상태 되감기·재전파의 기준 |
| `x_valid` | `bool` | `X`축 격자 위상 후보가 유효한지 여부 |
| `y_valid` | `bool` | `Y`축 격자 위상 후보가 유효한지 여부 |
| `phase_x_m` | `float32` | `panel_map` 기준 `X`축 위상 관측값(m) |
| `phase_y_m` | `float32` | `panel_map` 기준 `Y`축 위상 관측값(m) |
| `yaw_grid_rad` | `float32` | 격자축 기준 방위 관측값(rad) |
| `frame_seam_detected` | `bool` | 40–60 mm 모듈 프레임 이음매 검출 여부 |
| `candidate_count` | `uint8` | 무결성 게이트에 제출하는 유효 후보 수. `1`만 유일 후보로 인정 |
| `quality_score` | `float32` | 격자 관측 품질 점수. 단독으로 무결성 게이트를 통과시키지 않음 |
| `glare_ratio` | `float32` | 포화·동적 마스크 비율. 가림 및 재획득 판정의 보조 입력 |

한 축만 유효하면 해당 축과 방위만 부분 갱신한다. 후보 동률, 장기 가림, `vo_anomaly`는 즉시 정지·래치 조건이다.

### 5.6 `LocalizationHealth.msg`

| 필드 | 타입 | 의미 |
|---|---|---|
| `header` | `std_msgs/Header` | 무결성 상태 발행 시각 |
| `error_bound_x_m` | `float32` | `X`축 보수 오차 상한 `E_x`(m) |
| `error_bound_y_m` | `float32` | `Y`축 보수 오차 상한 `E_y`(m) |
| `cycle_slip_limit_m` | `float32` | 셀 점프 허용 상한. 기본 `0.08 m`이며 최소 격자 피치의 절반 |
| `cycle_slip_gate_ok` | `bool` | 두 축 오차 상한·후보 유일성·VO 감시 결과의 종합 통과 여부 |
| `vo_anomaly` | `bool` | 위상상관 VO가 트랙 공전·슬립 급증·셀 점프 이상을 감지했는지 여부 |
| `reacquire_consensus_count` | `uint8` | 고유 랜드마크 재획득 연속 합의 프레임 수 |
| `manual_resume_required` | `bool` | 재획득 후에도 운용자의 수동 재개가 필요한지 여부 |

게이트는 `E_x < cycle_slip_limit_m`와 `E_y < cycle_slip_limit_m`을 모두 요구한다. 위반 시 래치하고, 고유 태그 또는 측량 코너의 연속 3프레임 합의와 수동 재개 전까지 정상 주행을 허용하지 않는다.

### 5.7 `DockingStatus.msg`

```text
uint8 PHASE_IDLE=0
uint8 PHASE_STAGING=1
uint8 PHASE_ALIGN_FAR=2
uint8 PHASE_ALIGN_NEAR=3
uint8 PHASE_CAPTURE=4
uint8 PHASE_CAPTURED=5
uint8 PHASE_FAULT=6
```

| 필드 | 타입 | 의미 |
|---|---|---|
| `header` | `std_msgs/Header` | 도킹 상태 발행 시각 |
| `phase` | `uint8` | `PHASE_IDLE`부터 `PHASE_FAULT`까지의 도킹 단계 |
| `contacts_deenergized_verified` | `bool` | 양 충전 접점의 무전압·비통전 상태 이중 확인 여부 |
| `bridge_verified` | `bool` | 연속 브리지·지지턱·포획 가이드의 검증 여부 |
| `far_tag_visible` | `bool` | 원거리 `tag36h11` 관측 유효 여부 |
| `near_tag_visible` | `bool` | 근거리 `tag36h11` 관측 유효 여부 |
| `tof1_raw_m` | `float32` | `TOF1` 원시 수평 거리(m) |
| `rear_gap_m` | `float32` | 차체 후단과 도크 사이의 추정 여유 거리(m) |
| `lateral_error_m` | `float32` | 도크 정렬 횡오차(m) |
| `yaw_error_rad` | `float32` | 도크 정렬 방위 오차(rad) |
| `retry_count` | `uint8` | 현재 도킹 세션의 재시도 횟수 |

### 5.8 `HardwareStatus.msg`

| 필드 | 타입 | 의미 |
|---|---|---|
| `header` | `std_msgs/Header` | 하드웨어 상태 발행 시각 |
| `monotonic_ns` | `uint64` | 상태 표본의 로컬 단조시각 |
| `serial_connected` | `bool` | `/dev/ttyS5` 직렬 연결 상태 |
| `brake_commanded` | `bool` | 호스트가 브레이크 체결을 명령했는지 여부 |
| `physical_brake_confirmed` | `bool` | 독립 피드백으로 확인한 실제 물리 브레이크 체결 여부 |
| `roller_running` | `bool` | 롤러의 실제 회전 상태. 명령 상태와 별도 판정 |
| `serial_crc_errors` | `uint32` | 직렬 CRC 오류 누적 진단 카운터 |
| `serial_timeout_count` | `uint32` | 직렬 응답 시간 초과 누적 진단 카운터 |
| `battery_voltage_v` | `float32` | 배터리 버스 전압(V). 셀 보호 기능의 증거가 아님 |
| `bms_verified` | `bool` | 요구된 BMS·회생 보호 구성이 검증되었는지 여부 |

### 5.9 `SetArmState.srv`

| 구분 | 필드 | 타입 | 의미 |
|---|---|---|---|
| 요청 | `session_id` | `uint64` | 현재 autonomy 세션과 일치해야 함 |
| 요청 | `arm` | `bool` | `true`는 무장 요청, `false`는 해제·정지 요청 |
| 요청 | `operator_confirmed` | `bool` | 운용자의 명시적 확인. 자동 생성 금지 |
| 요청 | `reason` | `string` | 상태 전이 사유 |
| 응답 | `accepted` | `bool` | 요청 수락 여부 |
| 응답 | `resulting_state` | `uint8` | `SafetyState.STATE_*` 값 |
| 응답 | `message` | `string` | 거부 사유 또는 결과 설명 |

### 5.10 `ResetSafetyLatch.srv`

| 구분 | 필드 | 타입 | 의미 |
|---|---|---|---|
| 요청 | `session_id` | `uint64` | 현재 세션과 일치해야 함 |
| 요청 | `fault_cleared` | `bool` | 고장 원인이 물리적으로 제거되었는지에 대한 운용자 확인 |
| 요청 | `operator_confirmed` | `bool` | 운용자의 명시적 리셋 확인 |
| 요청 | `note` | `string` | 제거 조치와 현장 상태 기록 |
| 응답 | `reset` | `bool` | 래치 해제 성공 여부 |
| 응답 | `resulting_state` | `uint8` | 성공 시 `STATE_DISARMED` |
| 응답 | `message` | `string` | 거부 사유 또는 결과 설명 |

## 5.11 `config/spc_params.yaml` 안전 기본 정책

### 불변 안전 기본값

`config/spc_params.yaml`의 안전 게이트 및 기본 운용값:

| 필드 | 기본값 |
|---|---|
| `system.mode` | `shadow` |
| `system.workspace_root` | `/userdata/solar_panel_cleaner_ws` |
| `system.ros_domain_id` | `42` |
| `system.rmw_implementation` | `rmw_fastrtps_cpp` |
| `real_drop_protection_verified` | `false` |
| `unpowered_hold_verified` | `false` |
| `bms_regen_verified` | `false` |
| `stop_margin_verified` | `false` |
| `rear_drop_protection_verified` | `false` |
| `bridge_and_guides_verified` | `false` |
| `flat_ground_test` | `false` |
| `ground_beyond_panel_supported` | `false` |
| `reverse_budget_mm` | `0.0` |
| `derived_tof_deadline_ms` | `0.0` |
| `roller_default_enabled` | `false` |
| `required_consecutive_valid_tof_sets` | `3` |
| `min_hold_duration_s` | `600.0` |
| `max_hold_creep_mm` | `2.0` |
| `control.auto_vertical_fallback_allowed` | `false` |

- `*_verified` 안전 검증 플래그는 전부 `false`가 기본이다. 실측 합격 증거 없이 `true`로 바꾸지 않는다.
- `reverse_budget_mm: 0.0`은 자율 후진 거리·속도 예산이 없음을 뜻한다. 후방 하향 감시와 연속 지지 검증 전에는 증가시키지 않는다.
- `roller_default_enabled: false`이며 부팅·고장·정지·도킹·통신 상실·재기동 시 롤러는 기본 OFF다.
- `auto_vertical_fallback_allowed: false`이므로 수평 주행 실패 시 수직 왕복으로 자동 전환하지 않는다.

### ToF 기본 창

```yaml
tof_windows_mm:
  calibrated: false
  tof2_left:   {min_mm: 40, max_mm: 150, nominal_mm: 76,  outboard_m: 0.030}
  tof3_right:  {min_mm: 70, max_mm: 180, nominal_mm: 119}
  tof4_front:  {min_mm: 45, max_mm: 165, nominal_mm: 98}
```

모든 하향 채널 상한은 `150 / 180 / 165 mm`로 저상 바닥 오인 경계인 `276 mm`보다 엄격히 작다. 이 값은 잠정 벤치 기본값이며 `calibrated: false` 상태에서는 실측 보정 합격을 의미하지 않는다. `TOF1`은 후방 수평 센서이므로 하향 3채널 창에 포함하지 않는다.

### 통신·제어·위치추정·도킹 기본값

| 섹션 | 기본 정책 |
|---|---|
| `timing_and_qos` | `control_rate_hz: 20.0`, `control_deadline_ms: 50`, `command_ttl_ms: 100`, `tof_diag_max_age_ms: 250`, `mcu_watchdog_ms: 500`, `serial_device: /dev/ttyS5`, `serial_baud: 115200` |
| `kinematics_and_stopping` | `worst_case_downslope_accel_mps2: 3.355`, `min_net_braking_decel_mps2: 1.0`, `safety_factor: 1.5`, `panel_tilt_nominal_deg: 19.30`, `cleaning_tool_width_m: 0.60` |
| `localization` | `cell_pitch_x_m: 0.16`, `cell_pitch_y_m: 0.16`, `cycle_slip_limit_m: 0.08`, `min_reacquire_consensus_frames: 3`, `camera_min_rate_hz: 10.0`, `vision_p95_budget_ms: 80.0`, `max_ground_sampling_mm_per_px: 1.5` |
| `control` | `primary_sweep_axis: x`, `lane_spacing_m: 0.50`, `dock_exclusion_clearance_m: 0.60`, `max_lateral_p95_m: 0.020`, `max_yaw_error_deg: 3.0`, `max_crab_trim_ratio: 0.80` |
| `docking` | `tof1_inset_m: 0.05`, `camera_to_rear_m: 0.10`, `rear_cam_fx_px: 658.5`, `far_tag_size_m: 0.12`, `near_tag_size_m: 0.04`, `dock_final_max_speed_mps: 0.015`, `target_alignment_mm: 10.0`, `auto_retry_limit: 0` |

`tof_diag_max_age_ms: 250`은 진단 상한일 뿐 운행 허용 근거가 아니다. 실제 ToF 마감은 정지거리에서 역산한 허용 지연과 비교해 더 짧은 값을 사용하며, `mcu_watchdog_ms: 500`도 독립 하드웨어 차단이나 무전원 유지 검증을 대체하지 않는다.