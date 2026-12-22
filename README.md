# SOLARIX 솔라패널 자율 청소 로봇

SOLARIX는 경사진 태양광 패널을 위아래로 오가며 전방 롤러 브러시로 한 줄씩 청소합니다. 패널 끝에서 단차를 감지하면 후진해 다음 줄로 이동하고, 마지막 줄을 마치면 도크로 돌아갑니다.

[![SOLARIX가 도크를 출발해 차선을 정렬하고, 햇빛이 비치는 구간과 패널 가장자리를 지나 후진 도킹하는 모습](docs/media/solarix-demo.webp)](https://github.com/konor123/solar-panel-cleaner/releases/download/demo-2026-12-22/SOLARIX-demo.mp4)

**[전체 시연 영상 다운로드 · 1분 20초 · MP4 · 720p · 85 MB](https://github.com/konor123/solar-panel-cleaner/releases/download/demo-2026-12-22/SOLARIX-demo.mp4)** · [Android 앱 다운로드](https://github.com/konor123/solar-panel-cleaner/releases/latest) · [앱 빌드 가이드](android/README.md)

## 시연 영상 주요 장면

| 시간 | 장면 | 관찰 포인트 |
| --- | --- | --- |
| 00:00 | 도크 출차 | 도크를 빠져나와 첫 번째 청소 차선으로 진입합니다. |
| 00:19 | 차선 자동 정렬 | 두 점선은 로봇 폭에 맞춘 안내선입니다. 차체가 그 사이로 들어오며 다음 줄과 나란해집니다. |
| 00:29 | 직사광선 간섭 대응 | 패널에 강한 햇빛이 비치는 구간에서도 청소 주행을 이어갑니다. |
| 00:47 | 가장자리 감지와 후진 복구 | 패널 끝에서 뒤로 물러납니다. 00:51부터 같은 동작을 느린 화면으로 다시 보여 줍니다. |
| 01:03 | 도크 복귀 | 마지막 줄을 마친 뒤 도크 앞에서 방향을 맞추고 후진으로 진입합니다. |

## 주행 제어와 관제

| 기능 | 동작 | 관련 코드 |
| --- | --- | --- |
| 세로 왕복 경로 | 청소 구역과 브러시의 폭으로 차선 수를 계산합니다. 마지막 줄이 도크 쪽에서 끝나도록 차선 수를 짝수로 맞춥니다. | [경로 생성](src/spc_control/spc_control/vertical_route.py) |
| 차선 정렬 | IMU로 차체 방향을 추적하고 전방 카메라 영상으로 방향 오차를 보정합니다. | [주행 제어](src/spc_control/spc_control/vertical_runner.py) |
| 가장자리 대응 | 좌우 하향 거리 센서가 가장자리를 감지하면 패널 안쪽으로 방향을 틉니다. 청소 중 전방 하향 센서가 단차를 감지하면 롤러를 멈추고 후진한 뒤 다음 차선으로 전환합니다. | [복구 동작 테스트](tests/test_vertical_recovery.py) |
| 후진 도킹 | 후방 영상에서 도크의 두 접점을 찾아 진입 방향을 보정하고 후방 거리 센서로 정지 시점을 판단합니다. | [도크 복귀](src/spc_control/spc_control/dock_return.py) |
| 현장 관제 | 웹 대시보드와 SOLARIX LAN 앱에서 주행 경로, 거리 센서 값, 전후방 카메라 영상을 확인합니다. | [웹](dashboard/) · [Android](android/) · [제어 API](src/spc_control/spc_control/vertical_api.py) |

## 로봇 없이 경로 확인하기

저장소 루트에서 Python 3.10 이상으로 실행합니다. 아래 예시는 가로 3 m, 세로 2 m 구역을 0.5 m 간격의 6개 차선으로 나눕니다. 출력된 JSON의 `legs`에서 출차부터 후진 복귀까지 각 구간의 목표 위치와 방향을 확인할 수 있습니다.

```bash
python3 src/spc_control/spc_control/vertical_route.py --width-x-m 3 --length-y-m 2
```

NumPy, PyYAML, pytest, OpenCV가 설치된 환경에서는 주행 기본값을 확인하고 후진 복구와 도킹 동작을 모의 시험할 수 있습니다.

```bash
python3 tools/runner_fast.py defaults
python3 tools/runner_fast.py test recovery
python3 tools/runner_fast.py test dock
```

## ROS 2 Humble 센서 관측

세로 왕복 주행은 독립 실행기가 담당합니다. ROS 2의 기본 `shadow` 모드는 구동 명령을 보내지 않고 전후방 카메라, IMU, 좌표 변환(TF) 수신 상태를 확인합니다.

<details>
<summary>Stage 0 빌드 및 비구동 관측 절차</summary>

온보드에서는 트랙과 롤러의 구동 전원을 물리적으로 차단하고 차체를 고정합니다. [현장 시험 절차](docs/spec/04-field-test-runbook.md)에 따라 장치 점유 상태를 확인합니다. 카메라 디코더 빌드에는 Ubuntu의 `libturbojpeg0-dev` 패키지가 필요합니다.

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select spc_interfaces spc_bringup spc_hw_bridge
source install/setup.bash
colcon test --packages-select spc_bringup spc_hw_bridge --return-code-on-test-failure
colcon test-result --verbose
ros2 launch spc_bringup bringup.launch.py mode:=shadow
```

별도 터미널에서 저장소 루트로 이동한 뒤 센서 수집기를 실행합니다.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 run spc_hw_bridge sensor_capture
```

</details>

## 기술 문서

- [하드웨어와 시험 환경](docs/HARDWARE_AND_SYSTEM_AUDIT.md) · [센서 및 구동 인터페이스](docs/HARDWARE_SPECS_AND_INTERFACES.md)
- [현장 시험 기록과 경사면 슬립 분석](docs/FIELD_TEST_BASELINE.md) · [시험 영상 및 데이터](references/README.md)
- [시스템 명세](docs/spec/README.md) · [카메라 차선 관측](docs/spec/03-vision-localization-control-docking.md#camera-lane) · [도크 접점 검출](docs/spec/03-vision-localization-control-docking.md#dock-face)
- [오프라인 검증](docs/OFFLINE_TESTS.md) · [현장 시험 절차](docs/spec/04-field-test-runbook.md)
- [개발 계획](docs/PLAN.md) · [구현 및 검증 현황](TODOs.md) · [저장소 작업 지침](AGENTS.md)
