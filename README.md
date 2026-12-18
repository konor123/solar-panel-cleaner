# Solar Panel Cleaner

약 20도 기울어진 실물 태양광 패널 위에서 궤도형(트랙) 자동청소로봇이 낙하 없이 자율 주행하고, 16 cm 간격 솔라셀 격자 및 모듈 프레임 이음매 비전으로 경사로 슬립·크래빙 오차를 추정·보정하며, 우측 하단 충전·보관 공간으로 자율 복귀·도킹하는 **ROS 2 Humble** 기반 자율주행 소프트웨어 저장소입니다.

> **현재 안전 상태: P0 미통과 (NO-GO)**
> 무전원 제동·유지 미입증, 후방 하향 낙하 센서 부재, 직렬 버스(`/dev/ttyS5`) ToF 폴링 공백, 배터리 보호회로(BMS)·회생제동 흡수 장치 미검증이 해소되기 전까지 실물 무가드 주행·자율 후진·무인 자동충전을 금지하며 `shadow` 관측 및 격리 오프라인 재생만 허용합니다. 상세 근거는 [docs/HARDWARE_AND_SYSTEM_AUDIT.md](docs/HARDWARE_AND_SYSTEM_AUDIT.md)를 참조하십시오.

## 핵심 목표 및 우선순위

| 우선순위 | 단계 | 핵심 내용 |
|---|---|---|
| **P0** | 안전·전원·제동 계층 (선행 게이트) | BMS·회생제동 클램프 검증, `/dev/ttyS5` 저지연 스케줄링 및 독립 하드웨어 낙하 차단, 무전원 정지·유지 및 정지거리 예산 입증 |
| **P1** | 이중 스케일 슬립 보정 주행 | 16 cm 풀셀 격자 + 1.6 m × 1.0 m 모듈 프레임 이음매 기반 5상태 EKF 및 수평(`X`축) 왕복 커버리지 주행 우선(`Y`축 종슬립 추락 위험 고려) |
| **P2** | 우측 하단 수평 후진 도킹 | 이중 `tag36h11` + `TOF1` 기반 좌→우 수평 후진 정렬(목표 `≤ 10 mm`), 연속 브리지·V가이드·무전원 래치 기반 포획 |
| **P3** | 패널 엣지 인식 및 매핑 | 여유 시 안전 영역 내부에서 외곽 프레임·셀 종료선 검출 및 보수적 `OccupancyGrid`(20 mm 셀) 생성 |

## 검증된 하드웨어 및 테스트베드 기준선

- **컴퓨팅 / OS**: Firefly AIO-3576Q (RK3576 8코어 ARM64, RAM 7.7 GiB, `/`는 `overlayroot`, `/userdata` 영구 저장소 46 GB 여유), Ubuntu 22.04.5 LTS, **ROS 2 Humble**(`ROS_DOMAIN_ID=42`, `rmw_fastrtps_cpp`)
- **구동계 / MCU**: 궤도 구동(`GA42Y-4260-2480`, FOC MINI V4.0 × 2, `0.60 m` 전방 롤러 브러시), `STM32F103VGT6` 메인보드(`/dev/ttyS5`, 115200 8N1 `AI_CR02_v1.0`)
- **센서**: 전·후방 USB RGB 카메라(`1280×720`, OpenCV `4.5.4` `cv2.aruco` `DICT_APRILTAG_36h11`), `RION IMU760`(약 100 Hz, 경사 중앙값 `19.30°`), `VL53L0X` ToF 4채널(`TOF1` 후방 수평, `TOF2/3/4` 좌/우/전 하향, 후방 하향 없음), `RPLiDAR C1` 미연결
- **테스트베드**: 4열 × 3행(12모듈, 약 `6.4 m × 3.0 m`), 모듈당 10 × 6 풀셀(16 cm 격자) + `40–60 mm` 은색 이중 프레임 이음매, 우측 하단 개방형 도크 및 연장 알루미늄 데크

## 계획된 ROS 2 워크스페이스 구성 (`/userdata/solar_panel_cleaner_ws`)

```text
src/
├── spc_interfaces/     # 원시 타임스탬프·seq·status, 세션 ID·TTL·정지 사유 등 메시지 정의
├── spc_hw_bridge/      # 독립 브리지(2B), 직렬·V4L2·IMU 단독 소유
├── spc_safety/         # P0 다중 채널 낙하 감시, 후보 명령 중재, 소프트 지오펜스 및 정지 래치
├── spc_vision/         # 전 화각 보정·IPM·16 cm 셀/프레임 이음매·AprilTag·엣지 검출
├── spc_localization/   # 5상태 패널 평면 EKF, E < 80 mm 셀 점프 무결성 게이트, 이상감지 VO
├── spc_control/        # 수평(X축) 왕복 커버리지 FSM, +Y 차선 이동 가드, 도크 회피, 이산 코드 LUT 제어
├── spc_docking/        # P2 수평 후진 스테이징, 이중 마커·TOF1 정렬, 포획·복구 제어
├── spc_mapping/        # P3 외곽 엣지 기반 보수적 패널 지도 생성 (안전 경계 교집합 전용)
└── spc_bringup/        # vendor / shadow / autonomy 3모드 런치, 설정·단일 TF 발행자 검증
```

## 문서 및 명세 안내

- [docs/HARDWARE_AND_SYSTEM_AUDIT.md](docs/HARDWARE_AND_SYSTEM_AUDIT.md) — 실물 로봇·전장·센서·테스트베드 및 현장 로그 감사 보고서
- [docs/PLAN.md](docs/PLAN.md) — P0–P3 상세 자율주행 개발 계획서 (v0.2)
- [docs/spec/README.md](docs/spec/README.md) — ROS 2 인터페이스, 직렬 프로토콜, P0–P3 상세 기술 명세 및 현장 테스트 런북
- [docs/OFFLINE_TESTS.md](docs/OFFLINE_TESTS.md) — 로봇 없이 실행하는 ROS 2 격리 시험, 센서 rosbag 분석, Stage 1–4 계측 CSV 판정
- [TODOs.md](TODOs.md) — P0–P3 잔여 구현, 현장 실측 및 단계별 검증 작업 목록
- [AGENTS.md](AGENTS.md) — 저장소 작업·병렬 개발·안전 및 공개 저장소 보안 지침

## Stage 0 관측

`spc_hw_bridge/sensor_capture`가 전후방 카메라와 IMU를 읽고, 별도 프로세스인 `shadow`가 세 토픽을 구독합니다. 기존 코어·API·웹 서비스 및 기존 안전 감시는 비활성 상태입니다.

ROS 2 Humble에서 저장소 루트를 워크스페이스로 사용합니다. 온보드에서는 트랙·롤러 구동 전원을 물리적으로 차단하고 차체를 고정한 뒤 [Stage 0 절차](docs/spec/04-field-test-runbook.md)에 따라 실행합니다.

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select spc_interfaces spc_bringup spc_hw_bridge
source install/setup.bash
colcon test --packages-select spc_bringup spc_hw_bridge --return-code-on-test-failure
colcon test-result --verbose
ros2 launch spc_bringup bringup.launch.py mode:=shadow
```

카메라 디코더의 빌드 의존성은 Ubuntu의 `libturbojpeg0-dev`입니다. [Stage 0 소유권 확인](docs/spec/04-field-test-runbook.md) 후 같은 ROS 환경의 별도 터미널에서 수집기를 시작합니다.

```bash
source install/setup.bash
export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 run spc_hw_bridge sensor_capture
```

기본 `shadow` 모드는 카메라·IMU·TF 토픽을 구독하고 5초마다 수신 통계와 TF 관측 상태를 기록합니다. `mode:=vendor`는 서비스를 복원하거나 노드를 시작하지 않고 종료합니다. `mode:=autonomy`는 P0 미통과로 기동을 거부합니다.

## P1 비전 통합

1차 목표는 차선 유지입니다. 전·후방 원영상에서 [기준 격자선의 횡편차와 방향 오차](docs/spec/03-vision-localization-control-docking.md#camera-lane)를 관측합니다. 2차 목표는 이동거리 보정입니다. 3차 목표인 충전 도크 인식에서는 [후방 영상의 도크 전면과 두 접점](docs/spec/03-vision-localization-control-docking.md#dock-face)을 검출합니다.

## P1 오프라인 검증

ROS 2 Humble에서 [합성 rosbag 회귀 시험과 차선 측정값 판정](docs/spec/03-vision-localization-control-docking.md#p1-replay)을 실행할 수 있습니다. 합성 영상으로 셀 오인식·글레어·프레임 유실·영상 정지 시 위치 보정이 차단되는지 확인합니다.

## 계약 테스트

저장소 루트에서 Python 3.10 이상과 NumPy, PyYAML, pytest로 실행합니다.

```bash
pytest -v
```
