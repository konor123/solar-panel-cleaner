# Solar Panel Cleaner 상세 기술 명세서

이 디렉터리는 [하드웨어·시스템 감사 보고서](../HARDWARE_AND_SYSTEM_AUDIT.md)와 [자율주행 개발 계획](../PLAN.md)에 근거한 구현 명세를 정의한다. ROS 2 Humble 인터페이스, 하드웨어 프로토콜, P0–P3 안전·자율 계약, 현장 시험 절차를 하나의 추적 체계로 묶는다. 현재 기본 운용 모드는 `shadow`이며, P0 합격 전에는 무가드 실주행·자율 후진·무인 자동충전을 허용하지 않는다.

## 명세 구성

| 파일 | 범위 |
|---|---|
| [01-system-interfaces.md](01-system-interfaces.md) | 3모드 운용(`vendor`/`shadow`/`autonomy`), 9개 ROS 2 패키지 경계, `panel_map` REP-105 TF 트리, QoS·토픽·`.msg`/`.srv`·`config/spc_params.yaml` 계약 |
| [02-hardware-protocol-and-safety.md](02-hardware-protocol-and-safety.md) | `AI_CR02_v1.0` 직렬 프레임/CRC 명세, `IMU760` 프레임 규격, `/dev/ttyS5` 스케줄링, 독립 브리지(2B) 전환 조건, P0 상태 전이·명령 무결성·정지거리 `D`·ToF/롤러/후진/전장 차단 계약 |
| [03-vision-localization-control-docking.md](03-vision-localization-control-docking.md) | P1 전 화각 재보정·IPM·16 cm 격자+40–60 mm 이음매·5상태 EKF/`E < 80 mm` 게이트·VO 감시, 수평(`X`) 커버리지/`+Y` 차선 이동 가드/`Y` 방향 제한·2행 도크 회피·LUT, P2 수평 후진 도킹(`TOF1`/`tag36h11`/포획/충전 분리), P3 교집합 매핑 |
| [04-field-test-runbook.md](04-field-test-runbook.md) | 장비 현장 상주 시험자용 Stage 0–4 단계별 실측·검증 런북 및 합격 판정표 |

## P0–P3 추적표

| 단계 | 명세 절 | 계약 코드 / 스키마 | 시험 파일 |
|---|---|---|---|
| **공통 인터페이스** | `01` §1–§5 | `src/spc_interfaces/`, `config/spc_params.yaml` | `tests/test_interfaces_spec.py` |
| **P0** 직렬·안전·제동 | `01` §1–§5, `02` §1–§5 | `src/spc_hw_bridge/spc_hw_bridge/ai_cr02.py`, `src/spc_safety/spc_safety/safety_gate.py` | `tests/test_ai_cr02_protocol.py`, `tests/test_p0_safety_gate.py` |
| **P1** 비전·위치추정·제어 | `01` §2–§5, `03` §1–§3 | `src/spc_localization/spc_localization/integrity_gate.py`, `src/spc_control/spc_control/lane_guard.py` | `tests/test_p1_integrity_and_lane_guard.py` |
| **P2** 수평 후진 도킹 | `01` §2·§4–§5, `03` §4.1–§4.3 | `src/spc_docking/spc_docking/dock_geometry.py`, `src/spc_safety/spc_safety/safety_gate.py` | `tests/test_p2_dock_geometry.py`, `tests/test_p0_safety_gate.py` |
| **P3** 교집합 매핑 | `01` §2–§4, `03` §4.4 | `nav_msgs/OccupancyGrid` (P0–P2 안정화 후 선택 구현) | 현장 오프라인 재생 대조 (`04-field-test-runbook.md`) |

## 최소 검증

```bash
pytest -v
```

`pytest -v`는 순수 Python 계약과 ROS 2 메시지·설정 스키마 정합성만 빠르게 검증한다. ROS 2 Humble `colcon build`, 노드 기동, TF/QoS 통합 검사와 `/dev/ttyS5`·UVC·IMU·구동 하드웨어 검증은 온보드 SBC에서 `ROS_DOMAIN_ID=42`, `rmw_fastrtps_cpp` 환경으로 별도 수행한다. 실기 검증은 [04-field-test-runbook.md](04-field-test-runbook.md)의 선행 게이트와 보호 조건을 충족한 경우에만 진행한다.
