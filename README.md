# OmniARS Simulator — Isaac Sim 5.1 / Warthog / ROS 2 Jazzy

> **현재 기준 문서 (2026-11-20).** 아래의 “현재 메인 시뮬레이터 확정 사양”은
> `scripts/run_tile_stream.sh`가 실행하는 50 km 타일 스트리밍 메인 런타임의
> 소스 설정을 기준으로 한다. 이후의 과거 실험·회피 정책 설명과 충돌할 경우 이
> 절을 우선한다. 실험 중인 Warthog 관절 강성·차체 고정 후보는 메인 런타임에
> 적용하지 않았으며, 확정 사양에 포함하지 않는다.

## 현재 메인 시뮬레이터 확정 사양

### 구성과 좌표계

- Isaac Sim **5.1**, ROS 2 **Jazzy**, Fast DDS를 사용한다.
- 활성 로봇은 `assets/warthog/warthog.usd`를 `/World/Robots/WarthogFresh`에
  참조한 Warthog이다. 지형 USD 안의 legacy Warthog는 비활성화한다.
- 물리/센서 기준 차체 프레임은 `base_link`이며, RGB(`camera_rgb`), Depth
  (`camera_depth`), IMU(`imu_link`)는 차체에 고정된다.
- 기본 수동 입력은 Isaac Sim viewport를 클릭한 뒤 `W/A/S/D` 또는 방향키로
  사용하며, 외부 제어 입력은 `geometry_msgs/Twist`의 `/cmd_vel`이다.
  `/cmd_vel` 명령 timeout은 0.5 s이다.
- `run_rgb_camera.sh`는 단일 지형 장면, `run_tile_stream.sh`는 아래의 타일
  스트리밍 메인 장면을 실행한다. 두 실행기는 같은 센서/ROS 기본 계약을 쓴다.

### Isaac Sim이 직접 발행하는 ROS 2 토픽

| 토픽 | 메시지 | 현재 설정 / 의미 |
| --- | --- | --- |
| `/camera/color/image_raw` | `sensor_msgs/Image` | 전방 RGB, **1280×720**, 약 30 Hz, frame `camera_rgb` |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | RGB 내부 파라미터 |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | 전방 depth, `32FC1`, 단위 m, **0.3–40 m**, 약 30 Hz, frame `camera_depth` |
| `/camera/depth/camera_info` | `sensor_msgs/CameraInfo` | Depth 내부 파라미터 |
| `/imu/data` | `sensor_msgs/Imu` | Isaac Sim IMU, frame `imu_link` |
| `/joint_states` | `sensor_msgs/JointState` | 앞/뒤·좌/우 네 바퀴 관절의 위치·속도 |
| `/tf` | `tf2_msgs/TFMessage` | Isaac Sim의 동적 차체 Transform tree |
| `/clock` | `rosgraph_msgs/Clock` | 시뮬레이션 시간 |
| `/crevasse/detected` | `std_msgs/Bool` | 5-Ray 지면 탐침의 위험 후보 상태 |
| `/crevasse/raycast_distance` | `std_msgs/Float32` | 대표 지면 Raycast 거리 |
| `/crevasse/scan_active` | `std_msgs/Bool` | 크레바스 안전 감시 상태 호환 신호 |
| `/crevasse/scan_yaw_degrees` | `std_msgs/Float32` | 크레바스 안전 감시 yaw 호환 신호 |

`static_sensor_tf.py`는 별도 ROS 노드로 `base_link → camera_rgb`,
`base_link → camera_depth`, `base_link → imu_link` 정적 TF와 네 바퀴 TF를
발행한다. 기본 `run_tile_stream.sh`는 이 노드와 RViz 상태/위험영역 보조 노드를
함께 시작한다. 이 보조 노드와 RViz overlay의 상태는 Isaac Sim 핵심 센서 발행
계약과는 분리되어 있다.

### 크레바스·일반 장애물 안전 입력

- 크레바스 탐침은 전방의 서로 다른 횡방향 위치에 놓인 **평행한 5개 Ray**를
  사용한다. offset은 `-0.75, -0.38, 0, +0.38, +0.75 m`, 기본 하향각은 35°,
  최대 탐지거리는 15 m이다.
- 현재 메인 런타임의 센서 head 회전 fan-scan은 사용하지 않는다. 위
  `scan_*` 두 토픽은 호환성을 위한 상태 출력이며, 회전식 LiDAR나 완성된
  크레바스 형상 추정 결과를 뜻하지 않는다.
- RGB-D는 내부 전방 장애물 safety gate로도 사용된다. 컨테이너 등 일관된 전방
  깊이 장애물은 정지 판단에 사용할 수 있지만, 별도 `/obstacle` 공개 ROS 토픽은
  발행하지 않는다.
- `/crevasse/*`는 **안전 감지 신호**이며, 사전 지도 없이 장거리 크레바스를
  완전 회피하는 것이 검증된 자율주행 정책이라는 의미는 아니다.

### 50 km 타일 스트리밍과 Floating Origin

- 입력은 `tile_stream_50km` 아래 `x####_y####` 이름의 **1 km × 1 km** 타일이다.
- 시각 지형은 로봇 중심 원형 범위로 선택한다. 반경 **2.2 타일**에서 load하고,
  **2.4 타일** 밖에서 unload하는 hysteresis를 둔다. 한 update에서 최대 한 타일만
  바꾸므로 대량 동시 load/unload를 피한다.
- 물리 collision은 시각 타일과 독립적으로 **2×2 타일**만 활성화하고, 경계
  150 m 전에 다음 collision 창을 준비한다. collision 창은 항상 resident visual
  타일의 부분집합인지 검사한다.
- 전역 위치는 타일 인덱스와 `float64 global origin offset`으로 유지하고,
  PhysX/USD는 시작 타일을 기준으로 한 local 좌표를 사용한다. 로봇 local XY가
  **2,000 m**를 넘으면, 타일 변경이 없는 pre-step 경계에서 timeline을 pause한
  뒤 native `PxScene::shiftOrigin`과 resident static tile 변환을 같은 transaction으로
  적용한다. 이후 global offset을 commit하고 simulation을 재개한다.
- 따라서 어느 타일에서 시작해도 그 시작 타일은 local origin 근처에서 시작하며,
  지도상 전역 위치는 별도로 복원 가능하다. origin shift는 센서/물리 연속성을
  위해 pause 경계를 사용하므로, 완전히 끊김 없는 실시간 영상 스트림을 보장하는
  기능은 아니다.

### ESCAPE-Nav 통합 경로의 현재 범위

- 별도 실행기 `scripts/run_tile_stream_escape_nav_2km.sh`는 동일한 타일
  스트리밍·floating-origin 런타임을 재사용한다.
- adapter가 RGB를 `/camera/front/image_raw`로 relay하고, depth를 `base_link`
  frame의 `/livo/cloud` `sensor_msgs/PointCloud2`로 변환한다. start-relative
  `/localization_pose`도 별도로 제공한다.
- 현재 기본 실행은 **VLM 비활성화** 상태이며, 목표 추종과 LiDAR/point-cloud
  안전 제어가 `/cmd_vel`을 단독 발행한다. VLM 기반 회피 성능은 아직 본
  시뮬레이터에서 확정·평가된 결과가 아니다.

### 현재 확정 범위와 미해결 항목

- 확정: Warthog 참조·기본 센서 발행, 50 km 타일의 시각/충돌 분리 스트리밍,
  float64 전역좌표 관리, pause 기반 native floating-origin transaction.
- 미해결: 특정 지형·경사·충돌 조건에서 나타나는 Warthog articulation 차체
  pitch/관절 거동 안정화. 이를 임의의 차체 고정이나 실험용 강성 값으로 메인
  런타임에 덮어쓰지 않았다.
- 따라서 장거리 자율주행 성공률은 환경 자체의 확정 성능지표가 아니라, 이후
  ESCAPE-Nav/VLM 등 상위 주행 정책과 물리 안정화 조건을 함께 명시해 평가해야 한다.

GUI에서 Action Graph를 만들지 않고 Python 스크립트가 다음 작업을 모두
수행하는 최소 연결 예제입니다.

- 프로젝트의 USD 지형과 로컬 Warthog 로봇 불러오기
- Warthog 차체에 고정된 로봇 전방 RGB 카메라와 Depth 카메라 생성
- Isaac Sim 창에서 W/A/S/D 차동구동
- `/camera/color/image_raw` 발행
- `/camera/color/camera_info` 발행
- `/camera/depth/image_raw` 발행
- `/camera/depth/camera_info` 발행
- `/imu/data` 발행
- `/joint_states` 발행 (네 바퀴 회전 위치·속도)
- `/clock` 발행
- 1280×720, 약 30 Hz, `camera_rgb`와 `camera_depth` frame ID 사용

## 준비 사항

- Linux에 설치된 Isaac Sim 5.1
- ROS 2 Jazzy와 RViz2
- 기본 Fast DDS RMW 패키지

지형의 메인 USD는 다음 위치에 있어야 합니다.

```text
assets/ROS_terrain/testing_warthog.usd
```

최종 USD는 `/World` 하나를 루트로 사용하며 다음 구조로 정리되어 있습니다.

```text
/World
├── physicScene
├── environment
│   └── terrain
│       ├── Visual
│       ├── Collision
│       └── Containers
├── Robots
├── ROS2
├── materials
└── light
```

`Visual`은 PBR 재질을 렌더링하고, `Collision`은 보이지 않는 정적 triangle-mesh
collision 표면으로 동작합니다. 따라서 로봇이 바닥에 충돌하면서도 Visual의 PBR과
태양광이 가려지지 않습니다.
지형 교체 스크립트는 선택된 Visual 에셋 전체에 `TerrainOmniPBR` 재질을 자동으로
생성하고 바인딩합니다.

기존 USD를 같은 구조로 다시 정리해야 할 때는 Isaac Sim의 Python으로 아래
스크립트를 실행합니다. 최초 계층 정리 전 원본은
Warthog 메인 USD를 기준으로 다시 정리합니다.

```bash
/absolute/path/to/isaac-sim/python.sh scripts/reorganize_final_usd.py
```

하늘 배경용 HDR 파일은 다음 위치에 있어야 합니다.

```text
assets/hdri/snowscape-with-clouds-skydome_2K_1fe0b7fa-a3ab-4ad5-a141-2210689aee08.exr
```

현재 활성 로봇은 Warthog이며 다음 자산을 사용합니다.

```text
assets/warthog/warthog.usd
```

카메라는 `/World/Robots/WarthogFresh/base_link/camera_rgb`와
`/World/Robots/WarthogFresh/base_link/camera_depth`에 직접 생성됩니다.
차체의 자식이므로 로봇이 이동하거나 회전할 때 함께 움직입니다.
GUI 실행에는 별도의 `/World/Robots/WarthogFresh/base_link/camera_third_person`도
생성됩니다. 이는 뒤 7 m·위 3.5 m에서 차체와 전방 지형을 보는 잠긴 추적 카메라로,
viewport의 Camera 메뉴에서 선택할 수 있습니다. 시작 시에는 일반 `Perspective` 뷰가
로봇을 바로 바라보도록 배치됩니다. ROS 이미지 토픽이나 RGB/RGBD 영상에는 발행되지
않습니다.
영상 촬영용으로는 `/World/Robots/WarthogFresh/base_link/camera_cinematic_rear_right`도
함께 생성됩니다. 우측 후방 8 m·측면 11 m·위 2.4 m의 낮은 측면 위치에서 차체, 경사면, 전방 sensor
head와 상태 버튼의 회전을 함께 보도록 고정되어 있습니다. viewport의 Camera 메뉴에서 이 항목을 선택해
화면 녹화에 사용하면 됩니다.

스크립트는 원본 USD의 `/World/light/DomeLight`와
`/World/light/SunLight`를 사용합니다.
DomeLight는 RTX Real-Time과 호환되는 유한값의 압축 4K Snowscape HDRI를
사용합니다. 태양의 직접 조명은 별도의 SunLight가 담당합니다.
SunLight는 강도 500, 태양 각지름 0.5°, 태양고도 35°, 방위각 30°로 매번
동일하게 설정됩니다. Isaac Sim GUI에서 조명을 미리 켤 필요가 없습니다.

USD가 텍스처, 재질 또는 다른 USD를 상대경로로 참조한다면
`assets/ROS_terrain` 아래의 원래 폴더 구조를 그대로 유지하십시오. 프로젝트
폴더 전체를 옮겨도 스크립트가 상대경로로 지형을 찾습니다.

ROS 2 설치 확인:

```bash
source /opt/ros/jazzy/setup.bash
ros2 pkg executables rviz2
```

## 1. Isaac Sim 실행

프로젝트 루트에서 Isaac Sim 설치 경로를 인자로 전달합니다. 해당 폴더에는
실행 가능한 `python.sh`가 있어야 합니다.

```bash
scripts/run_rgb_camera.sh /absolute/path/to/isaac-sim
```

환경변수를 사용해도 됩니다.

```bash
export ISAAC_SIM_ROOT=/absolute/path/to/isaac-sim
scripts/run_rgb_camera.sh
```

다른 ROS domain을 사용한다면 실행 전에 양쪽 터미널에 같은 값을 지정합니다.

```bash
export ROS_DOMAIN_ID=10
scripts/run_rgb_camera.sh /absolute/path/to/isaac-sim
```

스크립트가 시뮬레이션을 자동으로 재생하므로 Isaac Sim GUI의 Play 버튼을
누르거나 Action Graph를 설정할 필요가 없습니다. 창을 닫거나 터미널에서
`Ctrl+C`를 누르면 종료됩니다.

지형, Warthog와 부착 카메라가 정상이라면 다음과 비슷한 로그가 나옵니다.

```text
Terrain USD: .../assets/ROS_terrain/testing_warthog.usd
HDR sky: .../assets/hdri/snowscape-with-clouds-skydome_2K_1fe0b7fa-a3ab-4ad5-a141-2210689aee08.exr
Warthog USD: .../assets/warthog/warthog.usd
Warthog requested pose: (...)
Warthog settled pose: [...]
Warthog wheel DOF indices: (...)
Mounted RGB camera: /World/Robots/WarthogFresh/base_link/camera_rgb
Mounted depth camera: /World/Robots/WarthogFresh/base_link/camera_depth
Camera chassis-local pose: (...)
Depth camera chassis-local pose: (...)
Terrain bounds: min=(...) max=(...)
Publishing RGB camera: /camera/color/image_raw (1280x720 @ ~30 Hz)
Publishing depth camera: /camera/depth/image_raw (1280x720 @ ~30 Hz)
Publishing IMU: /imu/data (imu_link)
Publishing wheel joint states: /joint_states
```

Isaac Sim 창을 한 번 클릭한 뒤 W/A/S/D 또는 키보드 방향키를 사용합니다.

- `W` 또는 `↑`: 전진 2.0 m/s
- `S` 또는 `↓`: 후진 2.0 m/s
- `A` 또는 `←`: 좌회전 180°/s
- `D` 또는 `→`: 우회전 180°/s
- `W+A`처럼 두 키를 함께 누르면 이동하면서 회전

키 입력이 들어오면 실행 터미널에 `Drive input: W -> W pressed`처럼 표시됩니다.
키를 놓으면 바퀴 명령은 0으로 바뀝니다.

### Warthog 기본 실행

Warthog 전용 장면은 아래 명령으로 실행합니다.

```bash
/home/hayoung/Desktop/ppk/OmniARS_Simulator/scripts/run_warthog_scene.sh \
  /home/hayoung/isaac-sim/isaac-sim-standalone-5.1.0-linux-x86_64
```

이 실행기는 Warthog 전용 ROS 2 런타임을 사용합니다. RGB, Depth,
CameraInfo, IMU, JointState, TF, `/clock` 토픽과 W/A/S/D 제어가 모두
활성화됩니다. Warthog 바퀴 드라이브의 감쇠와 Articulation 속도 반복 횟수도
Warthog 기준으로 맞춰져 있어 전진에서 후진으로
전환할 때 바퀴 목표 속도가 즉시 반대로 바뀝니다.

## 2. ROS 2 토픽 확인

새 터미널을 열고 Isaac Sim 실행 터미널과 같은 domain을 사용합니다.

```bash
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0

ros2 topic list
ros2 topic hz /camera/color/image_raw
ros2 topic hz /camera/depth/image_raw
ros2 topic hz /imu/data
ros2 topic echo /joint_states --once
ros2 topic echo /camera/color/camera_info --once
ros2 topic echo /camera/depth/camera_info --once
ros2 topic echo /imu/data --once
```

정상이라면 RGB와 Depth 이미지 토픽 모두 약 30 Hz로 측정되고 camera info가
한 번 출력됩니다. Depth 이미지는 `32FC1` 형식의 미터 단위 거리 영상입니다.

## 3. RViz2 실행

Isaac Sim을 실행한 뒤 새 터미널에서 아래 명령을 실행합니다.

```bash
cd /home/hayoung/Desktop/ppk/OmniARS_Simulator
scripts/run_rviz.sh
```

제공 프로필은 RGB, Depth, IMU, Warthog Wheel Status, Crevasse Detection 및
Crevasse Danger Zone을 함께 엽니다. `Isaac Sim RGB` 패널에 로봇 전방 지형과
HDR 하늘이 보이고, Warthog를 움직이거나 회전할 때 영상 시점도 함께 움직이면
정상입니다. 이미지 토픽은 센서 데이터에 맞춰 Best Effort QoS로 설정되어 있습니다.

### 크레바스 위험 감지

`Collision`의 단일 physics mesh에서 급경사 면을 추출해, 서로 이어진 벽면을
하나의 크레바스로 병합합니다. 현재 terrain에서는 5개 크레바스 영역이 계산되어
있고, 각 외곽선으로부터 5 m 이내를 위험영역으로 판정합니다.

감지 노드는 Warthog의 `World → base_link` TF 위치를 이용해
`/crevasse/detected`에 `std_msgs/Bool`을 발행합니다. RViz2에는 다음이 표시됩니다.

- `Crevasse Detection`: 차체가 위험영역 안에 있는지 보여 주는 텍스트
- `Crevasse Danger Zone`: 주황색 크레바스 경계와 반투명 빨간색 5 m 위험영역

`scripts/run_rgb_camera.sh`는 감지 노드를 자동으로 함께 실행합니다. 위험영역
마커는 Transient Local QoS로 발행되므로 Isaac Sim을 먼저 열고 RViz를 나중에
실행해도 표시됩니다. 맵(OccupancyGrid)은 사용하지 않습니다.

### 타일 스트리밍 크레바스 raycast 탐지

`run_tile_stream.sh`는 기존 지오펜스 노드를 실행하지 않습니다. 대신 Warthog
전방 `base_link/crevasse_probe`에 노란 안전 붐, 사각 센서 헤드와 작은 상태 버튼을 생성합니다. 평상시에는 PhysX collision mesh에
중력 기준 35° 아래 방향으로 15 m까지 정면 5개 ray를 쏩니다. 좌우 방향만 Warthog heading을
따르고 차체 pitch·roll은 보정하므로, 급경사 상승 중 ray가 하늘을 향해 최대거리 무반환을 내는
오탐을 막습니다. 내리막에서는 차체가 향하는 하향각의 80%만 추가로 반영해 최대 65°까지 더 아래를
보므로, 연속된 급내리막을 지면 단절로 오인하지 않습니다. 일반 지형 경사에 의한 단일 ray 변화를 걸러내기 위해, 평상시 거리보다 0.9 m 이상 갑자기 길어진 ray가
**2개 이상**일 때 크레바스 후보로 판정합니다. 단일 ray라도 15 m 최대거리까지 무반환이면 즉시 위험으로 처리합니다. 이때에만 헤드가
`-45° → +45° → 정면`으로 약 0.25초씩 천천히 회전하며, 같은 5개 ray로 주변 지면을 fan scan합니다.
fan scan의 좌우 관측은 정면 주행에서 학습한 거리와 비교하지 않고, 실제 15 m 무반환일 때만 해당 방향을 막힌 것으로 판단합니다. 최외곽 바퀴 guard ray는 단독 감지도 가능하지만, 연속 내리막의 느린 거리 증가를 막기 위해 한 표본에서 0.30 m 이상 급격히 길어질 때만 단독 경보를 냅니다.
스캔 중에는 정상 지면 기준거리 학습을 멈추므로 크레바스 값을 정상 지면으로 흡수하지 않습니다. 상태 버튼은 정상 초록, 스캔 중 황색, 후보 빨강입니다.

지형은 `tile_stream_50km/x####_y####` 좌표 디렉터리의 타일 세트입니다. 시작 시
실제 x/y 인덱스 범위를 자동으로 읽으므로, 타일을 추가해도 설정을 수정할 필요가 없습니다.
Visual은 고정 3×3·5×5 격자가 아니라 로봇 중심 원 안에 **타일 중심점**이 들어오는
타일만 유지합니다. 기본 inner load 반경은 **2.2 tile**, outer unload 반경은
**2.4 tile**이다. 1 km 타일의 정중앙에서는 13개가 `1–3–5–3–1` 마름모 모양으로
resident이며, 로봇이 타일 안에서 이동하면 경계 타일이 자연스럽게 한 개씩 바뀐다.
inner 원 안으로 새로 들어온 타일은 한 update에 최대 한 개만 load하고, outer 원 밖으로
나간 타일도 한 update에 최대 한 개만 unload한다. 2.2→2.4 tile 히스테리시스로
경계에서 차체가 흔들려도 같은 타일을 반복 load/unload하지 않는다.

collision은 visual 원과 별개로 로봇 위치를 기준으로 기존 **2×2 triangle collision**
정책을 유지한다. 물리 타일을 활성화하기 전에 해당 USD가 실제 resident인지 확인하는
안전검사만 남겨 두었으며, 반경이 2.2 tile이므로 정상 주행에서는 collision 후보가
visual 원 안에 미리 존재한다. 텔레포트나 비정상적으로 느린 USD 로드처럼 이 조건이
깨지는 경우에만 `Collision safety load`가 출력되며 필요한 타일을 즉시 보완한다.
Visual 타일은 `assets/textures`의 snow BaseColor·Normal로 만든 공유 OmniPBR 재질을
사용합니다. UV가 없는 1 km 지형에는 월드 좌표 투영을 적용합니다. 큰 질감은 약 48 m
주기, 세부 Normal은 7 m 주기·29° 회전·위상 오프셋으로 합성해 타일 같은 반복감을
줄였습니다. Roughness는 0.82의 균일한 무광 설원 값으로 유지하므로 반사광에서 이미지
사각형이 드러나지 않습니다. collision과 물리 마찰 재질은 별도로 유지됩니다.
`container_mesh.usdc`는 있는 타일에만 선택적으로 추가됩니다.

- `/crevasse/detected` — `std_msgs/Bool` 감지 결과
- `/crevasse/raycast_distance` — `std_msgs/Float32`, 현재 헤딩 중앙 ray의 미터 단위 거리
- `/crevasse/scan_active` — `std_msgs/Bool`, event fan scan 진행 여부
- `/crevasse/scan_yaw_degrees` — `std_msgs/Float32`, 현재 센서 헤드 yaw (도)

실행:

```bash
cd /home/hayoung/Desktop/ppk/OmniARS_Simulator
scripts/run_tile_stream.sh /home/hayoung/isaac-sim/isaac-sim-standalone-5.1.0-linux-x86_64
```

### 전역 좌표와 Floating Origin (현재 적용 상태)

50 km 타일 맵에서 PhysX 좌표가 원점에서 멀어지는 문제를 막기 위해, 타일 스트리밍
실행기에는 전역 지도 좌표와 PhysX/USD 로컬 좌표를 분리한 Floating Origin이 적용되어
있습니다. 이는 기존 타일 스트리밍, Warthog, ROS 2 실행 경로에 통합되어 있으며, 별도의
실험용 씬은 제거되어 있습니다.

- **전역 지도 좌표 (float64)**: `x0001_y0001` 타일의 왼쪽 아래를 `(0, 0) m`로 둡니다.
  1 km 타일이므로 `x0015_y0005` 내부 `(400.3, 204.6) m`는 전역
  `(14400.3, 4204.6) m`입니다. 전역 좌표는 타일 선택, 로그, 장거리 경로·ROS 연동의
  기준이며, PhysX float32 값을 누적해 복원하지 않습니다.
- **로컬 물리 좌표**: 매 실행 시 로봇이 포함된 시작 타일의 왼쪽 아래를 로컬 원점으로
  잡습니다. 따라서 어느 타일에서 시작해도 로봇과 인접 물리 타일은 원점 가까이에서
  시작합니다.
- **자동 재기준화**: 로컬 x 또는 y가 기본 **750 m**를 넘으면 500 m 격자로 재기준화합니다.
  PhysX를 잠시 pause한 상태에서 native `PxScene::shiftOrigin()`을 호출하고, 현재 resident인
  정적 타일 루트를 같은 양만큼 옮긴 뒤 float64 전역 오프셋을 갱신하고 재개합니다.
  로봇의 지도상 전역 위치는 변하지 않습니다.
- **타일 스트리밍과의 순서**: visual/collision 타일 구성이 필요한 프레임에는 타일 처리를
  먼저 하고 origin shift는 다음 조용한 pre-step으로 미룹니다. 따라서 USD 로드·언로드와
  PhysX origin shift가 같은 프레임에 겹치지 않습니다.

원하는 전역 지도 위치에서 시작하려면 아래처럼 x·y를 **함께** 지정합니다.

```bash
cd /home/hayoung/Desktop/ppk/OmniARS_Simulator
TILE_STREAM_SPAWN_GLOBAL_X=14400.3 \
TILE_STREAM_SPAWN_GLOBAL_Y=4204.6 \
scripts/run_tile_stream.sh /home/hayoung/isaac-sim/isaac-sim-standalone-5.1.0-linux-x86_64
```

기본 재기준화 값은 일반 실행에 그대로 두면 됩니다. 디버그 시험에서만 다음 환경 변수로
조정할 수 있습니다.

```bash
FLOATING_ORIGIN_REBASE_TRIGGER_M=2000 \
FLOATING_ORIGIN_REBASE_GRID_M=2000
```

네이티브 PhysX 호출 플러그인은
`native/physx.origin_shift.lab-0.1.0/bin/libphysx.origin_shift.lab.plugin.so`에 포함됩니다.
실행 시 플러그인이 없거나 attach에 실패하면 조용히 무시하지 않고 실행을 중단합니다.

현재 확인된 범위는 다음과 같습니다.

- 순수 좌표 변환 단위 테스트: 타일↔전역↔로컬 왕복 및 rebase 전후 전역 좌표 보존 확인
  (`tests/test_global_local_frame.py`).
- 실제 headless smoke test: `x0015_y0005`에서 시작해 native rebase 로그와 정상 종료 확인.
- 이전 독립 Warthog 검증: 4 m/s 목표 주행에서 rebase 전후 약 4.0 m/s를 유지하는 것을 확인.

아직 50 km 전체를 연속 주행하는 endurance/센서·ROS 통합 검증은 완료되지 않았습니다.
따라서 이 기능은 장거리 정밀도 문제를 줄이기 위한 현재 구현 상태이며, 실제 10 km 이상
시나리오에는 별도 장시간 검증이 필요합니다.

### 크레바스 자동 우회 시연

아래 전용 실행기는 타일 `x0003_y0001`의 남쪽 크레바스 하나를 대상으로 한
재현 가능한 단거리 시험이다. 출발점은 `(2950, 170) m`, 목적지는 `(2950, 430) m`이며,
직선 경로는 `x=2788–2995 m`, `y=217–353 m`의 크레바스를 가로지른다.

raycast 후보가 나오면 Warthog는 2 m/s 주행을 멈추고 fan scan이 끝날 때까지 대기한다.
fan scan에서 재확인된 경우에만 동쪽 안전 통로(`x=3010 m`)로 이동하고, 크레바스 북쪽
안전선(`y=380 m`)을 지난 뒤 목적지로 복귀한다. 재확인되지 않으면 새 우회 없이 기존
waypoint로 복귀한다. 즉 **감지와 정지 조건은 raycast**, 우회 통로만 반복 가능한 시연을
위해 고정했다. 일반 `run_tile_stream.sh`의 수동 주행 동작은 바뀌지 않는다.

```bash
cd /home/hayoung/Desktop/ppk/OmniARS_Simulator
scripts/run_crevasse_avoidance_test.sh /home/hayoung/isaac-sim/isaac-sim-standalone-5.1.0-linux-x86_64
```

실행 터미널에는 `candidate; stopped for fan scan`, `bypass right`,
`destination reached` 순서로 상태가 출력된다. 이 시연이 안정적으로 확인된 뒤,
fan scan 결과 자체로 좌·우 우회 방향과 장거리 waypoint를 선택하는 주행기로 확장한다.

### Chrono 고속 실행

화면을 보며 검증하거나 RViz 토픽을 확인할 때는 위의 일반 실행기를 사용한다.
반대로 자동 주행 결과와 저장 데이터만 필요할 때는 아래 Chrono 실행기를 사용한다.
이 모드는 **물리·collision·raycast 주기를 그대로 60 Hz로 유지**하고, Isaac Sim
viewport, RGB/Depth 카메라 render product, IMU/ROS 발행, RViz 보조 노드만 끈다.
따라서 GUI는 열리지 않으며 목적지 또는 낙하 종료 뒤 CSV/PNG 결과만 생성된다.

```bash
cd /home/hayoung/Desktop/ppk/OmniARS_Simulator
scripts/run_crevasse_avoidance_chrono.sh /home/hayoung/isaac-sim/isaac-sim-standalone-5.1.0-linux-x86_64
```

종료된 실행 폴더의 `summary.json`에는 시뮬레이션 시간 `duration_s`, 실제 대기 시간
`wall_duration_s`, 그리고 측정된 고속 배율 `real_time_factor`가 함께 기록된다.
이 값으로 이 컴퓨터에서 10 km 주행의 실제 소요 시간을 판단한다. 속도를 얻기 위해
physics timestep을 키우지는 않으므로, 빠른 실행과 일반 실행의 안전 판정 기준은 같다.

### 10 km Chrono 자율주행

단거리 시연을 완주한 뒤에는 아래 실행기로 장거리 raycast 주행을 실행한다. 출발점은
`(500, 500) m`, 목적지는 `(9500, 4858.899) m`이며 두 점의 직선 거리는 정확히
**10.0 km**다. 지도 가장자리에서 각각 500 m 떨어져 있어 타일 `x0001→x0010`,
`y0001→y0005` 스트리밍 전이를 충분히 통과한다.

```bash
cd /home/hayoung/Desktop/ppk/OmniARS_Simulator
scripts/run_crevasse_long_chrono.sh /home/hayoung/isaac-sim/isaac-sim-standalone-5.1.0-linux-x86_64
```

이 장거리 모드는 사전 크레바스 경계·geofence·terrain waypoint를 주행 판단에 읽지 않는다.
5개 고정 ray 중 하나라도 후보를 내면 `긴급 제동(0.4초) → 현재 heading으로 5 m 후진 →
좌측 +30° trial heading 정렬 → 저속 직진`을 수행한다. trial 주행 중 재감지까지의 실제 XY
누적거리를 측정하며, 기본 임계값 **4.5 m 미만**에서 다시 감지되면 첫 trial이 같은 크레바스를
제대로 벗어나지 못한 것으로 판단한다. 다시 제동·5 m 후진 후 원래 접근 heading 기준 반대편
`−30°`로 주행한다. 따라서 두 trial heading의 차이는 정확히 60°다.

4.5 m 이상에서의 재감지는 정상적인 다음 만남으로 보고 반대편 전환 없이 같은 규칙을 반복한다.
15 m를 새 후보 없이 주행한 경우에는 즉시 목적지 heading으로 복귀하지 않는다. 먼저 정지한
상태에서 목적지 heading으로 몸체를 돌리고, 새 five-ray 표본 3개가 모두 안전할 때만 재출발한다.
하나라도 위험이면 전진하지 않고 기존 우회 heading으로 돌아간다. 이후 새 후보가 나면 같은
규칙을 새 이벤트로 반복한다. 40회 초과 시에는 `avoidance_exhausted`로 기록하고 정지한다.
이 제어에는 fan scan과 센서 회전이 없으며, 목적지 좌표·현재 pose·실시간 raycast·RGB-D 외의
지도 정보는 사용하지 않는다.

목적지 도달 시 Isaac Sim은 자동으로 종료된다. 실행마다 아래처럼 독립된 폴더가 생성되며,
시스템 Python이 종료 뒤 지도 이미지를 자동 생성한다.

```text
outputs/crevasse_avoidance/YYYYMMDD_HHMMSS/
├── trajectory.csv    # 5 Hz: pose, tile, 상태, 목표 waypoint, ray/fan 상태
├── events.json       # 타일 진입, 감지, fan scan, waypoint, 종료 이벤트
├── route.json        # 출발·목적지·시험 우회 통로
├── summary.json      # 완주 여부, 시간, 방문 타일
└── run_map.png       # 타일 격자, 궤적, 실제 감지·우회·목적지 지도
```

기본 `run_map.png`는 실제 주행에서 얻은 정보만 강조한다. 즉 전체 크레바스 경계는
보이지 않으며, 빨간 `X`는 raycast 후보가 실제로 발생한 위치, 보라 마름모는 적용된
우회 waypoint다. collision mesh에서 오프라인 추출한 전체 크레바스 경계를 비교용으로
겹치고 싶을 때만 아래처럼 실행한다.

```bash
python3 scripts/plot_crevasse_avoidance_run.py outputs/crevasse_avoidance/YYYYMMDD_HHMMSS \
  --zones assets/ROS_terrain/tile_stream_crevasse_danger_zones.json --show-crevasses
```

차체가 최근 1.5초 기준으로 3 m 이상 급격히 낮아지고 하강 속도가 3 m/s를 넘으면
`crevasse_fall` 이벤트로 기록한 뒤 자동 종료한다. 완주가 아닌 경우에도 `summary.json`의
`reason`이 `crevasse_fall`로 남고 지도에는 검은 역삼각형으로 표시된다.

지형 USD를 변경한 뒤에는 위험영역 좌표를 다시 추출합니다.

```bash
/absolute/path/to/isaac-sim/python.sh scripts/export_crevasse_danger_zone.py
```

`Warthog Wheel Status`에는 네 바퀴의 실시간 회전 속도(rad/s)와 누적
회전각(deg)이 표시됩니다.

## 문제 해결

### 토픽이 보이지 않는 경우

두 터미널에서 아래 값이 동일한지 확인합니다.

```bash
echo "$ROS_DOMAIN_ID"
echo "$RMW_IMPLEMENTATION"
echo "$ROS_DISTRO"
```

기본값은 각각 `0`, `rmw_fastrtps_cpp`, `jazzy`입니다. Isaac Sim 터미널에
`RGB/depth camera example failed:`가 표시되었다면 그 뒤의 오류가 실제 초기화
실패 원인입니다.

### RViz에 `No Image received`가 표시되는 경우

먼저 발행 자체를 확인합니다.

```bash
ros2 topic info /camera/color/image_raw --verbose
ros2 topic hz /camera/color/image_raw
ros2 topic info /camera/depth/image_raw --verbose
ros2 topic hz /camera/depth/image_raw
```

RViz Image display의 Reliability가 `Best Effort`인지 확인하십시오.

## 로컬 테스트

Isaac Sim을 실행하지 않고 설정, 실행 계약, 런처 및 자산을 검사할 수 있습니다.

```bash
python3 -m pytest -v
python3 -m py_compile scripts/warthog_config.py scripts/warthog_rgb_depth_ros2.py
bash -n scripts/run_rgb_camera.sh
```

전체 ROS 2 영상 발행 검증에는 Isaac Sim 5.1 렌더링 런타임이 필요합니다.
