# 비구동 재생과 계측 기록 판정

모든 명령은 저장소 루트에서 실행한다. 합성 입력으로 검증한 결과와 실물 시험 결과는 구분한다. 장치 단독 소유권·실측 마감·기계 제동 등 현장 합격 조건은 [단계별 런북](spec/04-field-test-runbook.md)을 따른다.

## ROS 2 Humble 격리 시험

NumPy, PyYAML, pytest, rosbag2의 SQLite3 플러그인과 `rosbag2_py`를 사용한다. 다음 설정은 시험 터미널에만 적용한다.

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87
colcon build --packages-up-to spc_safety spc_vision spc_localization spc_control spc_docking
source install/setup.bash
colcon test --packages-select spc_safety --return-code-on-test-failure
colcon test-result --verbose
python3 tools/check_sensor_bag.py
python3 tools/check_p1_dds.py
```

- [안전 서비스 시험](../src/spc_safety/test/test_safety_replay.py)은 임의의 격리 네임스페이스에서 상태와 두 서비스를 검증한다. 50 ms 주기의 합성 관측으로 자체 점검을 진행한다. 구세션 후보를 넣은 뒤 최초 고장 표시, 수동 리셋 거부·수락, 세션 갱신 및 재무장 차단을 대조한다. 재생 상태는 `is_live_snapshot=false`이고 모든 출력 권한은 꺼져 있다.
- [센서 기록 시험](../tools/check_sensor_bag.py)은 합성 카메라 각 11장과 IMU 101개를 기록하고 다시 읽는다. 1초 구간의 예상 주기는 카메라 10 Hz, IMU 100 Hz다.
- [비전·측위 시험](../tools/check_p1_dds.py)은 패널 축으로 정렬한 영상과 알려진 초기 위치·속도를 사용한다. 정상 관측 4회 뒤 포화 영상에 래치되고 이후 13회 정상 영상에도 수동 복구 요구가 유지된다. 이 시험의 영상 헤더는 합성 단조시각이다. 실제 카메라의 시스템 시각을 단조시각으로 직접 대입하지 않는다.

## 실촬영 영상의 차선 추적

[차선 재생 도구](../tools/camera_lane_replay.py)는 한 카메라의 기준 사진에 표시한 160 mm 격자로 국소 평면 투영을 한 번 정한다. 같은 장착 상태·해상도에서 촬영한 후속 영상은 재표시 없이 처리한다. Python 3, NumPy, OpenCV Python 바인딩을 사용한다.

```bash
python3 tools/camera_lane_replay.py front grid-points.csv front-01.jpg front-02.jpg front-03.jpg
```

CSV 헤더는 `camera,frame,boundary_index,row_index,u_px,v_px`다. 기준 사진 번호는 기본 1이며 `--frame`으로 지정한다. `camera`는 `front` 또는 `rear`다. 한 셀 열의 왼쪽·오른쪽 경계에 각각 `boundary_index=0,1`을 주고, 가까운 가로 격자선부터 먼 쪽으로 `row_index=0,1,…`을 붙인다. 연속된 가로선 3개 이상의 좌우 교차점이 필요하다. 모듈 이음매를 가로지르는 구간은 제외한다.

도구는 기준 사진에서 표시한 셀 열을 확인한 뒤 후속 영상마다 65개 단면에서 좌우 경계 쌍을 찾는다. 경계별 탐색 반폭은 40 mm다. 양쪽 선으로 적합한 중앙선과 일치하는 단측 관측은 근·원단 가시성 확인에만 사용한다. 한 줄씩 출력하는 JSON의 `support`는 유일한 경계 쌍을 찾은 단면 수다. 근·원단 지지 부족 또는 쌍의 직선 잔차 초과 시 `valid=false`와 사유를 출력한다.

`offset_mm`는 가장 가까운 기준 가로선에서 측정하며, **영상 중앙선의 횡좌표 − 관측된 셀 중앙선의 횡좌표**로 계산한다. `angle_deg`는 카메라에서 멀어지는 방향으로 본 두 직선의 방향각 차이다. 둘 다 각 카메라 화면 오른쪽이 양수다. 이 출력은 반복 셀의 국소 관측이며, 절대 셀 번호와 차체 기준 TF는 별도 측량이 필요하다.

<a id="grid-travel"></a>

## 직선 이동거리 보정 재생

[거리 재생 도구](../tools/grid_distance_replay.py)는 차선 추적과 같은 카메라별 기준 사진·교차점 CSV를 사용한다. 두 카메라 모두 셀 열 내부의 가로선 두 개 이상에서 160 mm 주기를 확인해야 한다. 장착 상태가 일정한 동일 평면 직선 구간에서 전진을 양수, 후진을 음수로 기록한다. 선회 및 모듈 이음매를 건너 새로 시작한 구간은 따로 평가한다.

```bash
PYTHONPATH=src/spc_localization python3 tools/grid_distance_replay.py grid-points.csv front-ref.jpg rear-ref.jpg samples.csv \
  --max-speed-mm-s 200 --phase-error-mm 6 --agreement-mm 10 --max-skew-ms 5
```

`samples.csv` 헤더는 `front_ns,rear_ns,front_image,rear_image,encoder_ns,encoder_mm`다. 세 시각은 같은 단조 시계의 실제 취득 시각(ns)이며 카메라는 노출 시각을 사용한다. 영상 경로는 CSV 기준이다. 인코더는 같은 직선 축의 부호 있는 누적거리(mm)다. 인코더가 없는 기록은 두 인코더 칸을 전 행에서 비우면 양안 변위만 출력한다.

명령의 수치는 영상 변위 주입 시험에 사용한 예다. 실측 구간에는 실제 속도 상한과 프레임 간 위상 차의 총 오차 상한(투영·자세·슬립 모델 오차 포함), 허용 양안 거리 차, 허용 시각 차를 지정한다. 각 카메라에서 `속도 상한 × 실제 노출 간격 + 오차 상한 < 80 mm`일 때만 한 셀 이내의 부호 변화를 결정한다. 두 카메라의 증분과 누적 변위가 시각 차를 포함해 허용 범위에 들어야 한다.

각 출력에서 `travel_mm`는 최초 유효 쌍을 원점으로 한 양안 평균 변위다. `correction_mm = travel_mm − encoder_delta_mm`를 인코더 구간 거리에 더하면 영상 기준 거리가 된다. 단위 셀마다 위치가 반복되므로 기준 없이 끊어진 두 촬영 세트를 이어 붙일 수 없다. 첫 무효 행은 사유만 거리값 없이 출력하고 종료 코드 1로 중단한다. 입력 오류는 2, 정상 구간 완료는 0이다.

## 오프라인 모델

```bash
pytest -q
```

| 대상 | 입력과 결과 |
|---|---|
| [정적 TF와 승인 영역](../src/spc_bringup/spc_bringup/survey.py) | `load_survey(path)`가 JSON의 `approved=true`, `frame="panel_map"`, `bounds_m=[xmin,ymin,xmax,ymax]`와 `transforms`를 검사한다. 각 변환은 `parent="base_link"`, `child`, `xyz_m`, 단위 쿼터니언 `xyzw`로 구성한다. [센서·롤러 8개](spec/01-system-interfaces.md)의 중복과 누락을 거부한다. |
| [직렬 질의](../src/spc_hw_bridge/spc_hw_bridge/polling.py) | 응답에 채널 번호가 없는 하향 ToF는 한 번에 하나만 대기한다. 정지 요청은 대기 중인 질의를 취소한다. 타임아웃·손상·다중 응답은 스트림을 격리한다. 재연결에는 새 세션과 수신 버퍼 비움 확인이 필요하다. 드라이버 질의는 정지 상태에서 최악 지연과 여유가 모두 확보될 때만 모의 예약한다. |
| [안전 중재](../src/spc_safety/spc_safety/supervisor.py) | 측량된 직사각형에서 차체 돌출과 정지거리를 포함한 축별 도달 범위 및 측위 오차를 뺀 내부만 허용한다. 한 세션의 후보 소유자는 하나다. 해제 후 새 세션과 연속 자체 점검이 있어야 소유자를 바꿀 수 있다. |
| [수평 경로](../src/spc_control/spc_control/sweep.py) | `footprint_xy`는 양방향 자세와 차선 이동 구간을 모두 감싸는 보수적 영역이다. 직선과 차선 이동의 전체 점유 범위에서 도크 이격을 검사한다. 최소 회전 반경 때문에 차선을 건너뛰어야 하면 경로를 거부한다. 선회 궤적과 실제 이동은 별도 검증한다. |
| [크랩 보정](../src/spc_control/spc_control/crab.py) | 경사·속도대별로 계측한 코드 쌍을 입력한다. 10 Hz 횡오차와 100 Hz 방위·각속도로 후보를 계산한다. 최소 유지시간과 히스테리시스를 적용하고 트림 한도의 80% 초과, 관측 유실, 주기 오류에 정지한다. |
| [태그 투영](../src/spc_docking/spc_docking/tag_geometry.py)과 [포획 순서](../src/spc_docking/spc_docking/sequence.py) | 카메라 기준 각 태그 중심과 기울기를 독립 입력한다. 근거리 깊이 300–350 mm에서 인쇄 영역 전체의 시야 포함과 상호 비중첩을 검사한다. 거리 대조에는 같은 도크 기준면으로 환산한 값을 쓴다. 태그 소실·단측 포획·정렬 실패 시 자동 재시도하지 않는다. |

[가상 30분 부하 시험](../tests/test_offline_stress.py)은 질의 시작을 가상 취득 시각으로 둔다. 응답 10 ms, 채널 주기 125 ms이면 이전 표본의 최대 나이는 135 ms다. 응답 94 ms를 세 채널에 순차 적용하면 갱신 간격은 282 ms, 이전 표본의 최대 나이는 376 ms가 되어 진단 상한 250 ms를 넘는다. 실제 광학 취득 시각은 별도 계측한다.

## 기록 파일 검사

각 도구는 JSON으로 결과를 출력한다. 종료 코드 `0`은 해당 기록 기준 충족, `1`은 기준 미달, `2`는 입력 오류다. CSV 첫 행은 아래와 같은 순서로 작성하고 이진값은 `0` 또는 `1`을 사용한다.

### Stage 0 센서

```bash
python3 tools/sensor_audit.py recording
```

`recording`은 `metadata.yaml`을 포함한 rosbag2 디렉터리다. 세 토픽별 메시지 타입·프레임 ID·표본 수·시각 순서를 검사한다. 헤더와 기록 시각의 실효 주기·최대 간격은 각각 표시한다. QoS와 실제 노출 시각의 정확도는 현장에서 별도로 대조한다.

### Stage 1 하향 거리와 정전 유지

```bash
PYTHONPATH=src/spc_bringup python3 tools/window_audit.py ranges.csv --config config/spc_params.yaml
python3 tools/hold_audit.py hold.csv --recovery-ms 720000
```

- `ranges.csv`의 헤더는 `channel,range_mm,status`다. `tof2_left`, `tof3_right`, `tof4_front`의 전체 기록에서 최솟값·중앙값·최댓값과 상태 오류·창 이탈 건수를 센다. 정상 상태는 `0`이다. 설정 변경은 별도 보정 절차를 따른다.
- `hold.csv`의 헤더는 `elapsed_ms,cumulative_mm,persistent_creep,unpowered`다. 경과시간과 누적 변위는 0에서 시작한다. 예시의 720000 ms를 실측 최장 회수시간으로 바꾼다. 최소 600초, 누적 변위 2 mm 이하, 전 구간 무전원 및 지속 크리프 0건을 요구한다.

### Stage 2 인코더와 고장 주입

```bash
python3 tools/encoder_audit.py encoder.csv
python3 tools/bench_audit.py faults.csv
```

- `encoder.csv`의 헤더는 `side,direction,trial,reference_turns,encoder_turns`다. `left/right`와 `forward/reverse`의 각 조합에 기준 10회전과 양수인 측정 회전수를 3회씩 기록한다. 최대 절대 오차와 최대·최소 간 차이를 각각 10회전으로 나눈 값이 1% 이하여야 한다.
- `faults.csv`의 헤더는 `fault,trial,detected,breach,restarted,L_m,D_m,displacement_m,error_m,hold_m`다. `brake`, `controller`, `power`, `tof`, `estop`별로 고유 시험 ID가 30개 이상이어야 한다. 모든 행에서 검출 성공·침범 없음·자동 재출발 없음과 [정지 여유 부등식](spec/02-hardware-protocol-and-safety.md)을 확인한다.

### Stage 3 비전 부하

```bash
python3 tools/load_audit.py load.csv --start-ns 0 --end-ns 1800000000000 --hz 10
```

헤더는 `camera,exposure_ns,done_ns,valid,throttled,safety_miss,temperature_c`다. `front`와 `rear`의 노출·처리 완료 시각은 같은 시계로 기록한다. 실제 시험의 시작 이상·종료 미만 구간을 지정한다. 양쪽 모두 30분 이상, 유효 10 Hz와 처리 지연 p95 80 ms 이하 또는 15 Hz와 55 ms 이하, 열 스로틀링·안전 마감 누락 0건을 요구한다. [차선 판정](spec/03-vision-localization-control-docking.md#p1-replay)은 별도 수행한다.

### Stage 4 비통전 포획

```bash
python3 tools/capture_audit.py capture.csv
```

헤더는 `phase,trial,voltage_left_v,voltage_right_v,speed_mps,crab_deg,error_mm,left_captured,right_captured,retries`다. `internal` 20회 중 19회 이상, `official` 10회 모두 양측 포획과 절대 정렬 오차 10 mm 이하를 요구한다. 실패한 시도까지 포함해 양측 0 V, 속력 0.015 m/s 이하, 잔류 크랩과 재시도 0이어야 한다. 통전 충전은 별도 시험이다.
