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

## P0 ToF 마감 계산과 기록 검사

### 정지거리로 마감 계산

저장소 루트에서 [정지거리 부등식](02-hardware-protocol-and-safety.md)에 시험 조건별 실측값을 대입한다. 아래는 유효 거리 30 mm, 속도 0.015 m/s에서 실측 변위·오차·유지 여유·기타 지연을 모두 0으로 둔 계산 예다.

```bash
PYTHONPATH=src/spc_safety python3 -m spc_safety.tof_budget \
  --effective-l-m 0.030 --v-mps 0.015 --a-down-mps2 3.355 --b-brake-mps2 1.0 \
  --measured-disp-m 0 --measurement-error-m 0 --hold-margin-m 0 --other-delays-ms 0
```

[계산기](../../src/spc_safety/spc_safety/tof_budget.py)는 ToF 마감에 기타 지연을 더해 전체 지연을 구하고, 안전계수 1.5와 엄격한 부등식을 만족하는 최대 정수 밀리초를 출력한다. 예시의 결과는 `47 ms`다. 진단 상한은 `250 ms`이며 입력 범위를 벗어나거나 `1 ms`도 확보하지 못하면 `0`을 반환한다. 채널·부하·경사별 결과 중 최솟값을 사용한다. 미실측 항목이 있거나 결과가 `0`이면 운행 마감을 확정하지 않는다.

### 30분 수집 기록 검사

[검사기](../../src/spc_safety/spc_safety/tof_audit.py)는 한 부팅 세션에서 새로 취득한 하향 채널 표본을 수신 순서대로 읽는다. [TofArray](01-system-interfaces.md) 인덱스 1·2·3을 각각 `tof2_left`, `tof3_right`, `tof4_front`로 기록한다. 배열 재발행 시 이전 채널 값은 다시 기록하지 않는다. 채널별 원본 일련번호와 상태를 유지한다. `acq_ns`는 광학 취득 시각, `received_ns`는 수신 시각이다. 두 시각과 시험 시작·종료 시각은 같은 단조시계의 나노초 단위다.

```csv
channel,seq,acq_ns,received_ns,status
tof2_left,101,10000000000,10001000000,0
tof3_right,101,10000000000,10002000000,0
tof4_front,101,10000000000,10003000000,0
```

`START_NS`와 `END_NS`에는 기록된 시험 구간 경계를, `DEADLINE_MS`에는 도출한 마감을 지정한다.

```bash
PYTHONPATH=src/spc_safety python3 -m spc_safety.tof_audit \
  --start-ns "$START_NS" --end-ns "$END_NS" --deadline-ms "$DEADLINE_MS" < tof.csv
```

- 각 채널에서 시작부터 첫 수신까지, 이전 취득부터 다음 수신까지, 마지막 취득부터 종료까지의 최댓값이 `max_age_ns`다. 마감을 초과한 구간 수는 `deadline_misses`다.
- `missing`은 일련번호 사이의 누락 수, `sequence_errors`는 일련번호 중복·역전 횟수, `acquisition_errors`는 취득 시각 고착·역전 횟수다.
- 30분 이상 세 채널 모두 표본이 있고 모든 오류가 0이면 종료 코드 `0`, 기준 미달이면 `1`이다. 형식 오류, 잘못된 시각이나 마감, `STATUS_OK` 이외 상태는 종료 코드 `2`로 검사를 중단한다. 최대 부하와 드라이버 무응답 주입 여부는 [Stage 1B 시험 기록](04-field-test-runbook.md)에서 별도로 확인한다.
