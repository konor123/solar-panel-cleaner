# 현장 시험 기준선 및 선행 모의실험 분석 (Field Test Baseline)

본 문서는 `2026-11-21`부터 `2026-12-17`까지 축적된 실물 주행 로그, 직렬 진단 기록, 초기 시제품 시험 검토, 개루프 경사 보정 모의실험 및 장치 설정 기준선을 정량적으로 정리한 참고 자료다. 비식별 처리된 원시 CSV·JSON·JSONL 및 시험 영상은 [references/](../references/README.md)에 수록되어 있다.

---

## 1. 경사 횡단 슬립, 저속 고착 및 정지 밀림 (`2026-12-17`)

근거: [run_2026-12-17/telemetry.csv](../references/field_data/run_2026-12-17/telemetry.csv), [finished.json](../references/field_data/run_2026-12-17/finished.json), [mapping.json](../references/field_data/run_2026-12-17/mapping.json), [horizontal_slip_run_2026-12-17.mp4](../references/media/horizontal_slip_run_2026-12-17.mp4).

### 1.1 수평 1행 실주행 정량 결과 (`2 m × 2 m` 4행 설정)
- **실측 궤적 vs 내부 오도메트리 괴리**:
  - 영상 기준 실제 전진 거리 약 **`1.27 m`** 대비 경사 아래(`-Y`) 방향으로 패널 단변 약 `1/4`에 해당하는 **`0.264 m`(26.4 cm)** 가 이탈하였다(**슬립비 `20.79%`**, 경로 이탈각 **`11.74°`**).
  - 같은 구간에서 내부 오도메트리는 전진 **`1.498 m`**(`+18.0%` 과대 추정, 잔여 `0.502 m`), 횡변위 **`0.75 mm`**(실측 `264 mm`의 **`1/352`**)만 보고하여 엔코더·IMU 기반 추정이 경사 크래빙을 관측하지 못했다.
  - 경사 실측 중앙값은 **`19.30°`**, `mapping.json` 기록상 `RPLiDAR C1` 스캔은 **`0`회** (`IMU 11,558` 표본, 지도 생성 실패)였다.
- **저속 고착 및 타임아웃**:
  - 연속 **`641`건**의 `DRIVE` 레코드가 모두 `tof_low`, `tof_speed_override=true`, `turn30_speed_reason=approach_30cm` 상태로 잠겼으나 `slow_approach_latched=false` 및 3개 하향 ToF 모두 `SAFE`였다.
  - 평균 추정 속도 **`0.01385 m/s`**(코드 `12/13` 실측 중앙값 `0.0146–0.0160 m/s`, 최대 `0.0308 m/s`)에서 `2 m` 완주에 약 `144 s`가 필요했으나 분할 시간 예산 초과로 약 **`108 s`** 만에 `MOTION_PROGRESS_TIMEOUT`으로 종료되었다.
- **정지 확인 지연 및 회전 밀림**:
  - 종료 직후 정지 판정 완료까지 **`3.54 s`** 가 소요되었고, 요(Yaw) **`-2.06°`** 회전 밀림과 **`brake_confirmed=false`** 가 기록되었다.
- **시동 실패 선행 사례**: 같은 빌드에서 직전 시동 시도(`PANEL_START TOF4 STALE_OR_MISSING`)는 `TOF4` 거리 `97 mm`에도 불구하고 마지막 샘플 경과 시간이 **`1.81 s`** 에 달해 시동 단계에서 차단되었다.

---

## 2. `/dev/ttyS5` 직렬 버스 경합 및 `TOF4` 샘플 공백 (`2026-12-17`)

- **발생 현상**: 전방 하향 `TOF4` 허용 창은 `30–200 mm`이며, 고장 발생 시점 실측 거리 자체는 **`100 mm`** (직전 `101 mm` → `100 mm` → `98 mm`)로 정상 지지 범위였다. 그러나 호스트 판정 기준인 `panel_max_age_sec = 0.8 s`를 초과해 `channel: 4, reason: "GAP"`으로 즉시 정지했다.
- **호스트 단조시각(`host_monotonic_sec`) 기준 지연 분해**:
  1. 정상 질의–응답 왕복: `453.1646 s → 453.2442 s` (소요 **`79.6 ms`**, `101 mm`)
  2. 다음 정상 질의–응답: `453.6504 s → 453.7263 s` (소요 **`75.9 ms`**, `100 mm`)
  3. 고장 유발 질의–응답: `454.4705 s → 454.5646 s` (소요 **`94.1 ms`**, `100 mm`)
- **원인**: 2번째와 3번째 질의 사이 **송신 간격이 `820.2 ms`**, **응답 간격이 `838.3 ms`**(로그 기록 간격 `0.866 s`)까지 벌어졌다. 단일 UART(`/dev/ttyS5`, `115200 8N1`)를 모터 정지·비활성 확인·브레이크·`DRIVER_QUERY`·`TOF2/3/4`가 공유하는 가운데 **`read_deferred_until_driver_reply`** 가 반복 발생해 `TOF4` 샘플 갱신이 지연되었다.

---

## 3. 경사 주행 조사, `TOF4` 1 cm대 현상 및 안전 플래그 (`2026-12-16`)

근거: [run_2026-12-16/timeline.csv](../references/field_data/run_2026-12-16/timeline.csv), [stop_telemetry.jsonl](../references/field_data/run_2026-12-16/stop_telemetry.jsonl), [path_and_exit.csv](../references/field_data/run_2026-12-16/path_and_exit.csv).

### 3.1 `TOF4` 상시 1 cm대 관측 및 우측 경계 후퇴 이탈
- 3회 시험(`95 / 88 / 110` 경로 이벤트)에서 전방 하향 `TOF4`는 최소/중앙/최대가 각각 **`13/16/19 mm`**, **`11/15/18 mm`**, **`12/15/18 mm`**(`valid=true`), 상세 `timeline.csv` `1,834`건 전체에서도 **`11–20 mm`** 에 머물렀다(이후 12/17 주행에서는 기구 간섭 해소 후 중앙값 `98 mm`, 범위 `54–125 mm`로 정상화).
- 같은 시험에서 우측 경계 대응 진입 시:
  - `t = 399.806 s`: `TOF3 = 550 mm` (`EDGE`)로 `side_recovery` 진입
  - `t = 405.923 s`: 목표 후퇴 `0.300 m` 대비 최대 추정 후퇴 **`0.1533 m`** 에 그침
  - `t = 416.822 s`: 우측 `EDGE` 재발 → `t = 419.635 s` 후퇴 추정 **`-0.0430 m`**, 방향 오차 **`-12.69°`** (작업자 수동 접촉과 겹쳐 순수 제동 거리로 산정 불가).

### 3.2 안전 플래그 불일치 및 고정 환산 계수
- 마지막 자세 경사(`body_tilt_deg`) **`18.26°`** 상태에서도 작업 프로파일에 `ground_beyond_panel_supported=true`, `flat_ground_test=true`, `relaxed_feedback_bringup=true`, `reaction_margin_verified=false`, `real_drop_protection_verified=false`가 기록되어 평지 시험 전제가 경사 현장에 잔존했음이 확인되었다.
- 거리 환산에는 과거 스캔 회귀 계수 `1.7709562`에 현장 목측 `2.0 m` vs `2.3 m` 비율 **`1.15`** 를 곱한 **`2.0365996`** 이 일괄 적용되었으며, `c1_navigation.updates = 0`으로 주행 중 실시간 위치 보정은 동작하지 않았다.
- 속도 복구 패치(`14 → 18` 코드, `5%–35%` 명령 비율; 피드백 연령 `> 1.2 s`일 때 코드 `13` 임시 제한) 역시 **명령 코드의 복구일 뿐 실측 속도·경사 접지·제동 거리를 입증하지 않았음**이 명시되어 있다.

---

## 4. 개루프 경사 보정 모의실험 기준선 (`2026-12-16`)

근거: [sim_slope_study/candidate.json](../references/field_data/sim_slope_study/candidate.json), [weights.json](../references/field_data/sim_slope_study/weights.json), [robust_summary.csv](../references/field_data/sim_slope_study/robust_summary.csv), [folds.csv](../references/field_data/sim_slope_study/folds.csv).

- **모형 구성**: `480×270` 단안 영상에서 17개 표본점(1–3행 9점 학습, 4행·복귀 8점 평가)을 추출해 정규화 패널 좌표에서 64단계 1차 지연 동역학(`u` 명령 한계 `±0.15`, 단계당 `18–60%` 반영, 응답 배율 `0.75–1.25`)으로 기존 게인(`[0.0585, 0, 0]`)과 후보(`[0.054, 0, 0]`)를 비교했다.
- **정량 결과 (패널 전체 높이 대비 % 오차)**:
  - 5개 직선 구간 기본 응답 끝점 오차: `0.382%` → **`0.305%`** (중간점 연결 경로 `0.585%` → `0.536%`), 응답·지연 변동 조건 `0.686%` → `0.630%`, 구간별 LOO 교차검증 `0.661%`.
  - 영상 마킹 `1 px` 정규 섭동(2,000회) 시 기울기 추정치 5–95 백분위가 **`0.0424–0.0652`** 에 걸쳐 두 후보가 불확실성 범위 내부에서 겹쳤다.
  - 응답 배율을 `0.75 / 1.0 / 1.25`로 고정할 경우 최적 계수는 **`0.0735 / 0.0555 / 0.0440`** 으로 변해, 실차 명령 대비 횡이동 응답 미측정 영향이 후보 간 차이(`0.0045`)보다 지배적이었다.
  - 또한 위치 관측 편향 `±3%p`가 더해지면 탐색 정책(CMA-ES / PGPE)의 끝점 오차가 각각 **`2.997%` / `3.000%`** 까지 악화되었다(동 조건 고정 후보 `1.025%`).
- **설계 시사점**: 개루프 고정 횡보정 계수만으로는 차선·기울기·응답 변동을 상쇄할 수 없으며, 회전 오차 잔류·낙하 방지·제동·도킹이 모형에 빠져 있으므로 **16 cm 격자 기반 폐루프 비전 추정 + 실차 동정 LUT**가 필수적이다.

---

## 5. 초기 시제품 결함 및 시험 검토 기준선 (`2026-11-21`)

1. **배터리 보호 및 전극 노출**: 6S 배터리팩 내부 보호보드(BMS) 부재 및 과거 시험 중 배터리 화재 이력이 확인되어 무인 자동충전 금지 및 입회 하 전용 DC 충전, 후면 노출 전극 물리 절연이 요구되었다.
2. **구동·기구 제약**: `100:1` 감속비 적용으로 정지 밀림은 완화되었으나 최고 속도 상한 부족, 무팬 구조에 따른 직사광선·발열 제약, 롤러 브러시 하중 및 본체 높이 저감 과제가 도출되었다.
3. **자동충전 미성숙 및 도크 간섭**: 초기 자동충전은 시연 수준으로 스프링 접촉핀 미접촉이 발생했고, **2행 주행 시 전방 롤러 브러시가 도크와 충돌해 도크로부터 `60 cm` 초과 이격 출발이 필요**함이 보고되었다.
4. **평지 반복 주행 말미 정지**: 평지 시험 영상 말미에 약 `20 s` 및 `40 s` 이상 원인 미상 지속 정지가 관측되었으나, 작업 완료·ToF 보호·위치 추정 실패·통신 오류를 구분하는 상태 로그가 부재했다.

---

## 6. 기존 설정 및 보정 파일 불일치 기준선

근거: [wheel_odometry.json](../references/configs/wheel_odometry.json), [distance_calibration.json](../references/configs/distance_calibration.json), [continuous_motion.json](../references/configs/continuous_motion.json).

| 파일명 | 주요 설정 값 | 감사상 확인된 불일치 · 주의사항 |
|---|---|---|
| `wheel_odometry.json` | `left/right_gear_ratio: 50.0`, `wheel_base_m: 0.41`, `wheel_diameter_m: 0.12558`, 인코더 `6,147,000` / `6,211,620` | 실차 `100:1` 교체 사양 및 타 설정 `0.42 m` 윤거와 상이, 출력축 실회전 벤치 동정 필요 |
| `distance_calibration.json` | `correction_ratio: 0.51210663`, `translation_scale: 1.7709562`, `ground_distance_verified: false` | 줄자 실측이 아닌 초기 스캔 회귀치(`2.63–2.68 m`) 기반이며, 빌드에 따라 `1.15`배(`2.0366`) 추가 곱셈 적용 |
| `continuous_motion.json` | `revision: "V63R2"`, `read_only_compiled_policy: true`, `normal_turn_wire_code: 13`, `normal_reverse_max_wire_code: 13`, `physical_trial_passed: false` | 실기 시험 미통과(`physical_trial_passed: false`) 상태이며 컴파일 바이너리 전용 정책으로 직접 수정 불가 |
