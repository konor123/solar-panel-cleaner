# 참고 자료 (`references/`) 안내

본 디렉터리는 공개 가능한 상용 부품 데이터시트, 비식별화된 기준 설정 파일, 현장 주행 로그 및 경사 보정 모의실험 데이터, 비식별 테스트베드 영상·사진을 보관한다.

## 디렉터리 구성

### `datasheets/` — 상용 부품 데이터시트
- `ROC-RK3576-PC_Specification_CN.pdf`: RK3576 온보드 보드 사양서
- `OIDelec_FOC_MINI_V4_Motor_Driver.pdf`: FOC MINI V4.0 BLDC 모터 드라이버 매뉴얼
- `GA42Y-4260_BLDC_Motor_Specification.pdf`: GA42Y-4260 유성 감속 BLDC 모터 사양서
- `VL53L0X_ToF_Sensor_Guide.pdf`: VL53L0X 단일 포인트 ToF 거리 센서 가이드
- `RPLIDAR_C1_Datasheet.pdf`: RPLiDAR C1 2D ToF 라이다 데이터시트
- `RION_IMU760_User_Manual.pdf`: IMU760 6축+3축 지자기 관성센서 사용자 매뉴얼

### `configs/` — 비식별화된 기준 설정 스냅샷
- `wheel_odometry.json`: 바퀴 직경·감속비(`50.0` 구 설정)·윤거(`0.41 m`)·인코더 카운트 기준 파일
- `distance_calibration.json`: 스캔 회귀 기반 거리 보정 계수 스냅샷 (`board_id`는 `<REDACTED>`로 치환)
- `continuous_motion.json`: 연속 주행 이산 코드(`12/13`) 및 `physical_trial_passed: false` 설정

### `field_data/` — 현장 로그 및 개루프 모의실험 데이터
- `run_2026-12-17/`: 수평 1행 실주행(`20.79%` 하향 슬립 및 `MOTION_PROGRESS_TIMEOUT`)의 `telemetry.csv`, `video.csv`, `stop_telemetry.jsonl`, `finished.json`, `mapping.json`
- `run_2026-12-16/`: `1,834`건 주행 타임라인(`timeline.csv`), 정지 텔레메트리(`stop_telemetry.jsonl`), 경로·종료 요약(`path_and_exit.csv`)
- `sim_slope_study/`: `480×270` 영상 표본점 기반 개루프 횡보정 계수(`0.0585` vs `0.054`) 민감도·교차검증 결과(`candidate.json`, `weights.json`, `observations.csv`, `points.csv`, `legs.csv`, `folds.csv`, `robust_summary.csv`)

### `media/` — 비식별 테스트베드 영상 및 정지 프레임
- `horizontal_slip_run_2026-12-17.mp4`: 약 20도 실내 4×3 태양광 패널 어레이 수평 1행 주행 및 `20.79%` 하향 슬립 관측 영상
- `panel_array_overview_2026-12-17.jpg`: 4×3 모듈 어레이 출발 자세 전경 정지 프레임
- `raw_front_1280x720.jpg`: 전방 USB RGB 카메라 원본 프레임(16 cm 풀셀 격자·롤러 커버 하단 약 18% 차폐 확인용)

## 연계 기술 문서
- [docs/HARDWARE_SPECS_AND_INTERFACES.md](../docs/HARDWARE_SPECS_AND_INTERFACES.md)
- [docs/FIELD_TEST_BASELINE.md](../docs/FIELD_TEST_BASELINE.md)
- [docs/HARDWARE_AND_SYSTEM_AUDIT.md](../docs/HARDWARE_AND_SYSTEM_AUDIT.md)
- [docs/PLAN.md](../docs/PLAN.md)
