# Solar Panel Cleaner 작업 목록 (TODOs)

> **현재 단계: P1 이중 스케일 비전 슬립 보정 주행**
> 미검증 상태의 실주행·자율 후진·무인 자동충전은 허용하지 않는다. 상세 안전 기준과 판정표는 [docs/spec/02-hardware-protocol-and-safety.md](docs/spec/02-hardware-protocol-and-safety.md) 및 [docs/spec/04-field-test-runbook.md](docs/spec/04-field-test-runbook.md)를 따른다.

---

## 완료된 기준선 (문서 · 명세 · 계약 테스트)

- [x] 실물 하드웨어·ROS 2·센서·테스트베드 감사 및 현장 기준선 문서화 ([docs/HARDWARE_AND_SYSTEM_AUDIT.md](docs/HARDWARE_AND_SYSTEM_AUDIT.md), [docs/FIELD_TEST_BASELINE.md](docs/FIELD_TEST_BASELINE.md), [docs/HARDWARE_SPECS_AND_INTERFACES.md](docs/HARDWARE_SPECS_AND_INTERFACES.md))
- [x] P1–P3 자율주행 상세 계획 수립 ([docs/PLAN.md](docs/PLAN.md), 수평 `X`축 왕복 우선 및 `Y`축 자동 전환 금지 반영)
- [x] ROS 2 Humble 인터페이스 스키마(`src/spc_interfaces/`: `.msg` 8종, `.srv` 2종) 및 무출력 안전 기본 파라미터([config/spc_params.yaml](config/spc_params.yaml)) 정의
- [x] 상세 기술 명세 및 현장 테스트 런북 작성 ([docs/spec/README.md](docs/spec/README.md), `01`–`04`)
- [x] 순수 Python 핵심 안전·프로토콜·위치추정·제어·도킹·세로 주행 모듈 및 빠른 단위·회귀 테스트 구현

---

## [비구동 재생 및 기록 검사](docs/OFFLINE_TESTS.md)

- [x] Stage 0 합성 rosbag에서 양안·IMU 토픽, 프레임 ID, 주기와 최대 공백 검증
- [x] 직렬 질의 모의 스케줄링·지연·재연결 시험과 수동 리셋·구세션 차단 ROS 2 격리 시험
- [x] P1 영상–격자–위치 무결성 ROS 2 격리 재생, 수평 직선 경로와 차선 이동 영역 검사, 계측 코드 쌍 기반 크랩 보정 모의 시험
- [x] P2 이중 태그 원근 투영과 인계 범위, 비통전 포획 상태 전이 및 실패 후 재시도 차단 모의 시험
- [x] 정적 TF·승인 영역 입력 검사와 하향 ToF, 무전원 유지, 인코더, 고장 주입, 양안 처리 부하, 비통전 포획 기록 판정 도구 구현

## Stage 0: 온보드 빌드 및 비구동 `shadow` 관측

- [x] [`spc_bringup`](src/spc_bringup/) Stage 0 런치 구현 및 Humble 격리 시험 (기본 `shadow`, `vendor` 선택 시 서비스 변경 없음, `autonomy` 거부, 설정 검증, 센서 수신 통계, TF 발행자 충돌 검출)
- [x] 온보드 ARM64의 `/userdata/solar_panel_cleaner_ws`에서 ROS 2 Humble 패키지 `spc_interfaces`·`spc_bringup` 격리 빌드 및 시험 통과
- [x] [서비스·자식 프로세스·장치 FD·재시작 정책과 명령 토픽 감사](docs/HARDWARE_AND_SYSTEM_AUDIT.md#stage-0) 완료. 독립 브리지(`2B`)로 개발 경로 확정
- [x] 기존 코어·API·웹 2개 백업 및 자동 시작·재시작 차단. 기존 프로세스 23개 종료와 장치 4개 점유 해제 확인
- [ ] 차단·고정 상태에서 별도 승인된 전원 재인가 후 기존 서비스·장치 점유·명령 발행자 부재 재검증
- [x] `2B` 수신 파서의 [오프라인 재생 시험](tests/test_ai_cr02_replay.py) 통과. 관측 ToF 응답 3종의 단일 비트 손상 192건에서 후속 정상 프레임 복구, 혼합 입력 재생 중 입력 채널 역송신 0바이트
- [ ] 펌웨어별 원시 캡처와 독립 브리지 통합 후 ACK 시간 초과·MCU 재부팅·재연결에서 의도치 않은 구동 출력 및 구세션 수락 0건 확인 ([전환 조건](docs/spec/02-hardware-protocol-and-safety.md))
- [x] `spc_hw_bridge/sensor_capture` 구현. 격리 Humble에서 합성 양안 MJPEG·IMU 입력, 전후방 토픽 매핑·시각·QoS 및 충돌 종료 검증
- [x] 전·후방 V4L2 카메라에서 단조 시계의 노출 시작 시각(`ts-monotonic`, `ts-src-soe`) 확인
- [ ] 트랙·롤러 전원 차단 및 차체 고정 후 온보드 수집기 빌드·카메라 실물 방향·IMU 시각 출처를 확인하고, `shadow`와 동기 rosbag 수집 및 `cam1`/`cam2` 실효 주기(`Hz`), 최대 프레임 공백, `IMU760` `100 Hz`, QoS 일치, CPU 온도 기준선 확인

---

## 세로(`Y`축) N자 주행 MVP 및 격리 제어 (`:8091`)

- [x] `3 m × 2 m` 세로 N자 6차선 경로 생성기 구현 ([`vertical_route.py`](src/spc_control/spc_control/vertical_route.py), 도크 좌측 이탈 `0.20 m` → 우회전 90° → 세로 왕복 → 도크 앞 정렬 및 직선 후진 복귀)
- [x] 온보드 독립 주행 실행기 및 현장 시험 반영 보정 구현 ([`vertical_runner.py`](src/spc_control/spc_control/vertical_runner.py): 기본 배율(`DEFAULT_*_SCALE`)·기본 속도 코드(`DEFAULT_*_CODE`, 현행 기준값은 `vertical_runner.py` 상수 정의 참조), `X`축 상측 바퀴 차동 기본값 `0.988` + IMU 수평 보정, 직진 목표 90도 스냅 및 전방 비전 기반 IMU 드리프트 보정, 하강 `±2°` 초과 시 단일 트랙 조향 허용·연장 제거, 측면 `ToF2`/`ToF3` 기본 활성화 및 감지 측 바퀴 증속 안쪽 복귀 조향(`15°` 편향 상한·단발/비유효 무시·해제 시 `x_origin` 재설정·회전 편향·`--no-side-tof-guard` 비활성 옵션·대기 중 `ToF2`/`ToF3`/`ToF4` 유지·연속 실패 측면 채널 백오프(`8`연속 / `8–30 s`, 무효 해제 `6`연속, 회전 중 생략, 대기 `6`회 / `15 s`)·교차 `TOF*: FAIL` `0xFFFF` 제외·API `fusion.states`/`side_steer`/`side_recoveries` 노출), `ToF4` 감지 후 후진 중 `ToF4` 무시·`20 cm` 연속 활성 후퇴(하강·상향 방향 회전 1차 `10 cm`·하강 `code 14` 재승격·유지, 평지 비청소 1차 `4 cm`, 상향 회전 `ToF1` 대기 생략, 반복 감지 시 최대 `8`회 `20 cm` 연속 활성 후퇴, 단일 트랙 음수 관성 조기 탈출 방지, 복구 실시간 `flush`·구동기 원시 기록, 복구 방위 이탈(`15°` 초과)·후방 근거리(`250 mm` 이하)·부분 진전 타임아웃(`30 s`) 경고 전환, 초기 위치 일시 누락 시 시간 기반 후진 폴백) 및 `uphill`/`downhill`/`shift_lane` `EARLY_FINISH` 즉시 다음 90° 회전 연계(`exit_dock`·비청소 회전은 `RESUMED` 유지), 회전·직진 전환 정착 대기 `50 ms` 이하 제한·방향 반전 재확인 송신·회전 종단 선행 정지/역회전 복구·직진 진입/종료 구동기 조회(`180 ms`, 초기 `6`회/복구 `4`회 재시도) 및 `ToF1` 전환 대기 중간 `0x61` 유지, 연속 롤러 가동, 경사면 완화 정지 규칙(`turn_uphill` `12 s / 35° / 10회`, `exit_dock` `8 s -5 cm` / `12 s 양축 정지`, `TURN/LEG_TIMEOUT 180 s`) 및 `reverse_to_dock` 근접 비전 소실 시 `ToF1` 활성화(`span >= 0.03` `2`연속 검출·`to_origin <= 1.5 m`)·초기 워밍업/간헐 누락 내성(`8190`/`8191`·워밍업 `None` `6`회·주행 중 `1–2`회)·`ToF1` 기동 실패 쿨다운 재시도(`8`회 / `3.0 s`) 및 중·원거리 탈락 저빈도 프로브 자동 복구(`2.0 s` / `15`회)·`<= 120 mm` 최우선 즉시 정지·복귀 거리 20% 추가 후진 한도·`encoder_proximity`(블라인드 최대 `1.00 m`/저스팬 최대 `0.60 m`, 복귀 거리 비례 상한) `ToF1` 자동 활성·도크 복귀 중 `ToF3` 제외(`ToF2` 유지)·`ToF1` 활성 후 `ToF4` 생략·`ToF1 <= 350 mm` 교대 1축 구동기 조회 및 주기 중간 `ToF1` 확인·`+20%` 경계 일시 누락 1회 재조회·실측 근거리(`<= 1000 mm`) 제한 연장(`+0.80 m`)·근거리(`<= 350 mm`, 마지막 유효 `ToF1` 위치 기준) 탈락 클램프·이중맹 시 기존 `+20%` 경로 유지, 직렬 교차 프로세스 락)
- [x] AI-CR02 ToF 모드·시작·정지 opcode(`0x10`–`0x42`) 확장 ([`ai_cr02.py`](src/spc_hw_bridge/spc_hw_bridge/ai_cr02.py)) 및 부팅·대기 중 ToF 상시 활성화 유지 (`SerialTofKeeper`, 실패 백오프·UART 절단 방지)
- [x] 온보드 `/userdata/solar_panel_cleaner_ws/trial_routes/` 격리 HTTP 제어 API(`:8091`, [`vertical_api.py`](src/spc_control/spc_control/vertical_api.py)) 배포 및 `spc-vertical-api` 서비스 기동
- [x] Android 원격 제어 앱(`v2.2.0` Release) 및 현장 관제 대시보드 연동
- [ ] 3차 세로 N자 주행 시험 완주 확인, 상세 주행 로그 회수·분석 및 업힐·다운힐·`X`축 최종 보정치 확정 ([현장 비교 시험표](docs/spec/04-field-test-runbook.md))
- [ ] 온보드 재부팅 시 강신호 2.4 GHz AP 자동 우선 연결 안정화

---

## P1: 이중 스케일 비전 위치 추정 및 수평(`X`축) 왕복 커버리지

비전 통합은 **차선 유지 → 이동거리 보정 → 충전 도크 인식** 순서로 검증한다.

1. **차선 유지** — [카메라별 차선 관측](docs/spec/03-vision-localization-control-docking.md#camera-lane)으로 횡편차와 방향 오차를 기록하고, 독립 실측 기준과 부호를 대조한 뒤 보호 차선 제어를 검증한다.
2. **이동거리 보정** — 노출 단조시각, 셀 인덱스와 이음매를 기준 좌표에 연결하고 이동거리 오차를 실측한다.
3. **충전 도크 인식** — [도크 전면과 두 접점](docs/spec/03-vision-localization-control-docking.md#dock-face)의 검출 범위를 접근 각도·조명별로 검증한다. 도크 태그 인계 거리와 정렬 오차를 별도로 실측한다.

### 현장 측량 · 카메라 · 온보드 부하
- [ ] 4×3 모듈 외곽, 10×6 셀 양축 피치, 패널–데크 틈 폭·하중, 2행 도크 간섭 다각형, 차체 기준 `base_link` 센서 TF 줄자 실측
- [ ] 전·후방 카메라 전 화각 30장 이상 재캘리브레이션 + 독립 보류 10장 검증(유효 ROI `p95 <= 5 mm`, 최대 `<= 10 mm`) 및 결합 `undistort + IPM` LUT 생성
- [ ] 무팬 RK3576 조건(`640×360` / `960×540` 회색조 ROI) 30분 양안 캡처·로깅·제어 동시 포화 시험 통과(유효 `>= 10 Hz`, 처리 `p95 <= 80 ms`, 열 스로틀링·안전 마감 누락 `0건`)

### P1 ROS 2 노드 구현 및 보호 차선 검증 (Stage 3)
- [x] 전·후방 `rgb8` 원영상 → 마스크·결합 IPM → 차선 횡편차·방향 오차, 셀 위상·이음매 후보 ROS 2 관측 경로 구현
- [x] 160 mm 고정 격자 기준 양안 동시 정차 추적 약 10초. 전방 153/153장, 후방 143/143장 유효. 도크에 가린 후방 기록 5장 무효 처리
- [x] [직선 거리 보정 재생](docs/OFFLINE_TESTS.md#grid-travel) 구현. 실촬영 영상에 넣은 ±20 mm 전후 변위·모의 인코더 과대 추정을 온보드에서 대조하고, 셀 모호성·시각 공백·양안 불일치 시 보정 중단 검증
- [x] 정차 거리 기준선 확인. 양안 각 60장 촬영 후 워밍업 2초 제외, 노출 시각 차 35 ms 이내 28쌍 전부 수락, 원점 대비 최대 절대 변위 0.27 mm 이내
- [ ] 보호 직선 전진·후진에서 양안 원영상·노출 단조시각·부호 있는 인코더 누적거리·독립 기준거리 동시 수집. 같은 시작점과 종점에서 보정 전후 오차 및 거부 구간 기록
- [ ] 카메라별 차선 관측값을 공구 기준 횡편차·차체 방위 오차로 대조하고, 실측 보정으로 보호 차선 제어 연동
- [ ] 후방 태그와 지지면 관측 검증
- [ ] `spc_localization` 노드 구현 (5상태 패널 평면 EKF, 노출 시각 되감기·재전파, `CycleSlipGate` `E < 80 mm`·연속 3프레임 합의 재획득, 위상상관 VO 이상감지)
- [ ] `spc_control` 노드 구현 (이산 코드 LUT 기반 10 Hz/100 Hz 계층 크래빙 보상, `X`축 왕복 플래너, `+Y` 차선 이동 비전/ToF 가드, 2행 `> 0.60 m` 도크 회피, `Y`축 자동 전환 금지)
- [x] [합성 rosbag 회귀 시험](docs/spec/03-vision-localization-control-docking.md#p1-replay)에서 정상 관측 18건 수락, 양축 양방향 1셀 점프·글레어·프레임 유실·영상 정지 주입 시 무경보 오인덱스 `0회` 확인
- [ ] 실측 보정과 독립 기준 좌표를 적용한 현장 rosbag에서 셀 인덱스·이음매·지연 보상 오차 검증
- [ ] 테더 구속 하 `X`축 양방향 각 5회 차선 시험 통과(공구 횡오차 `p95 <= 20 mm`, `yaw <= 3°`, `s + 2*e_max <= W_eff`, 안전 트립 `0회`)
- [ ] `+Y` 차선 이동 시 비전 `Delta y_cell` 및 `TOF2`/`TOF3`/`TOF4` 교차 검증 동작 확인(인코더 단독 판정 금지)
- [ ] 수평 주행 실패 시 수직(`Y`) 왕복으로 자동 전환되지 않음 확인 및 전체 어레이 왕복·스테이징 복귀 연속 5회 통과(개입·침범·오정합·누락 `0회`)

---

## P2: 우측 하단 수평 후진 도킹 (`<= 10 mm`)

- [ ] 패널–데크 `30–50 mm` 틈 연속 하중 브리지판, 하향 지지턱, V형 포획 가이드, 무전원 기계식 래치, 양측 포획 확인 스위치 설치
- [ ] 도크 이중 `tag36h11`(`120 mm` 원거리 / `40 mm` 근거리) 배치·인계(`Z = 0.30–0.35 m`) 및 `Z = 0.10 m` FOV 한계 투영 검증
- [ ] `spc_docking` 노드 구현 (`spc_control`과 상호 배타 전환, `TOF1`+태그 교차 정렬, `abs(v) <= 0.015 m/s` 및 크랩 제거, 기본 자동 재시도 `0회`)
- [ ] Stage 4 비통전(`0 V`) 기계 포획 시험 통과(접점 정렬 `<= 10 mm`, 내부 반복 `19/20`, 공식 시험 `10/10`)
- [ ] 정격 BMS·접점 절연·인터락 검증 완료 후 별도 전기적 자동충전 수용 시험 판정(기계 포획 합격과 분리)

---

## P3: 외곽 엣지 인식 및 교집합 매핑 (여유 시 · 1순위 축소 대상)

- [ ] P1–P2 안정화 이후 잔여 일정 확보 시 `spc_mapping` 구현 (`20 mm` 셀 `nav_msgs/OccupancyGrid`, 미관측 `-1`, 내부 이음매·도크 제외, 승인 안전 경계 다각형 교집합 전용)
- [ ] 오프라인 재생 대조로 줄자 실측 대비 법선 `p95`·최대 오차, 패널 외부 오분류율, 경계 누락률 평가
