# 10 km 주행 및 Floating Origin 검증 보고서

작성일: 2026-11-15  
대상: `OmniARS_Simulator`의 Warthog, 50 km 타일 지형, native PhysX origin shift

## 결론 요약

- **원점 이동 자체가 Warthog 물리를 불안정하게 만든 증거는 이번 검증에서 발견되지 않았다.**
  직접 구동 검증에서 원점 이동 전후 30초의 평균 평면 속도는 각각
  **0.4213 m/s**, **0.4194 m/s**였고, yaw의 변화도 각각
  **+0.00268 rad**, **-0.00019 rad**로 연속적이었다.
- 반면 현재 10 km 자율주행은 첫 원점 이동까지 도달하지 못했다. 이는 원점
  이동 실패가 아니라, `LongRunRaycastAvoidanceController`/`StableDriveCommand`
  구간이 약 40초 후 휠 목표 속도를 0으로 유지해 진행이 멈춘 **원점 이동 전의
  주행 제어 문제**다.
- 따라서 Floating Origin은 유지하고, 다음 개발은 장거리 경로추종 정지 원인을
  별도로 계측·수정한 뒤 10 km 시험을 다시 수행해야 한다.

## 시험 구성

### A. 10 km 자율주행 시도

| 항목 | 값 |
|---|---|
| 시작 전역 좌표 | `(500.0, 500.0) m` (`x0001_y0001`) |
| 목적지 | `(9500.0, 4858.899) m` |
| 직선거리 | 약 10 km |
| 실행 모드 | Chrono (60 Hz 물리, RGB/Depth/ROS 렌더 미사용) |
| 원점 이동 기본 정책 | trigger 750 m, grid 500 m |
| 로그 | `/tmp/omniars_10km_origin_run.log` |
| 출력 경로 | `outputs/crevasse_avoidance/20261114_181804/` |

### B. 원점 이동 직접 구동 검증

자율주행·크레바스 회피·회전 명령을 모두 제외하고, 동일한 Warthog에 네 바퀴
동일 속도 목표만 주었다. 시작 위치는 `x0017_y0005`의 전역 `(16250, 4050) m`다.

| 항목 | 값 |
|---|---|
| 동작 | 2초 정지 → 100 m 직진 → 2초 정지 → 100 m 후진 |
| 원점 이동 시험값 | trigger 300 m, grid 250 m (짧은 시험용; 운영 기본값 아님) |
| 실제 이동 | `delta=(250, 0) m` |
| 재배치 시각 | 물리 시간 `169.650 s` |
| 재배치 당시 전역 좌표 | `(16300.015, 4000.355) m` |
| 원시 데이터 | `outputs/warthog_straight_diagnostic/20261114_183032/straight_drive.csv` |
| 실행 로그 | `/tmp/omniars_origin_direct_audit3.log` |

원점 이동 transaction은 PhysX를 잠시 pause하고 `PxScene::shiftOrigin()`을 호출한
뒤, resident static tile의 USD local transform을 동일한 반대 방향으로 옮기고,
마지막으로 float64 `global_origin_offset`을 commit한 후 재개한다. Warthog
articulation은 PhysX가 직접 이동시키며 USD transform을 별도로 덮어쓰지 않는다.

## 정량 결과

| 지표 | 원점 이동 전 30초 | 원점 이동 후 30초 |
|---|---:|---:|
| 평균 평면 속도 | 0.4213 m/s | 0.4194 m/s |
| yaw 변화량 | +0.00268 rad | -0.00019 rad |
| 샘플 수 | 3,598 | 3,600 |

추가 관측값:

- 전역 위치 좌표의 median frame-to-frame 이동량: **0.00702 m**
- 원점 이동 frame의 최대 위치 샘플 간 간격: **0.02817 m**. 한 frame의
  좌표 표본 간격일 뿐, 이후 속도·yaw가 지속적으로 튀는 현상은 없었다.
- 200 m 왕복 종료 시 시작점과의 평면 거리: **0.0747 m**, yaw 차이:
  **0.00641 rad (0.37°)**. 이는 경사진 실제 지형·휠 구동의 왕복 누적 오차이며,
  원점 이동 직후 30초 연속성 지표와 분리해 해석했다.

## 10 km 시나리오 결과

시나리오는 약 `173.0 s`의 물리 시간까지 진행됐으나, 전역 이동량은 약
`42.85 m`에 머물렀고 native rebase 조건에 도달하지 못했다. 로그상 초기에는
네 바퀴 목표가 `6.667 rad/s`로 설정돼 전진했지만, 약 40초 이후 양쪽 목표가
모두 `0 rad/s`로 유지됐다. 이 구간에 크레바스 Raycast 후보나 RGB-D 장애물
검출 기록은 없었다.

따라서 이번 10 km 실패 원인은 다음처럼 좁혀졌다.

1. 원점 이동 전 발생했으므로 Floating Origin transaction이 원인이 아니다.
2. 물리 접촉 붕괴가 아니라 상위 주행 제어가 정지 명령을 계속 보낸 상태다.
3. 다음 시험에는 `StableDriveCommand`의 heading/alignment gate와
   `LongRunRaycastAvoidanceController` 상태 전이를 CSV로 기록해, 정지 상태를
   만든 정확한 조건을 확인해야 한다.

## 센서 프레임 연속성 검증

`scripts/run_origin_shift_sensor_video.sh`는 화면 녹화가 아니라 실제 장착 RGB
카메라(`/World/Robots/WarthogFresh/base_link/camera_rgb`)의 원본 렌더 프레임을
저장한다. RGB, Depth, IMU의 기존 ROS publisher도 같은 렌더 모드에서 활성화된다.

이번 시험은 일반적인 MP4 캡처와 다르게, pause의 벽시계 시간이 영상에서 숨겨지지
않도록 다음 네 상태를 하나의 frame sequence에 기록했다.

1. 정상 주행 RGB frame
2. `paused_before_shift`: timeline pause 및 render update 완료 후 frame
3. `paused_after_shift`: native PhysX shift + static tile 동기화 + float64 offset
   commit 뒤, **여전히 pause 상태**에서 render update 완료 후 frame
4. timeline resume 뒤 첫 frame과 이후 정상 주행 frame

### 실제 결과

| 항목 | 결과 |
|---|---:|
| 전체 감사 RGB frame | 1,950장 |
| 저장 실패 frame | 0장 |
| timestamp 역행 | 0회 |
| rebase 전 pause frame | sequence 975, `33.616668420 s` |
| rebase 후 pause frame | sequence 976, `33.616668420 s` |
| 재개 첫 frame | sequence 977, 같은 simulation timestamp |
| 이후 첫 시간 증가 | sequence 978, `33.650001755 s` |
| pause 전/후 global XY·yaw | 동일 (`(16259.018, 4040.954) m`, `-0.788495 rad`) |
| pause 전/후 local X | `259.018 → 9.018 m` |

즉 local PhysX/USD 좌표만 250 m rebasing 되었고 전역 좌표와 자세는 보존됐다.
RGB mean absolute difference는 frame 975→976에서 **0.150/255**, 976→977에서
**0.000/255**였다. pause 중 변환으로 인한 센서 영상의 큰 jump 또는 blank frame은
관측되지 않았다.

최종 영상은 sequence 75~1876을 30 fps로 인코딩한 **60.067초** clip이다. rebase
pause frame이 영상 약 30.0초에 위치하므로 전·후 각각 약 30초를 포함한다.

- MP4: `outputs/origin_shift_frame_audit/20261115_161624/origin_shift_rgb_30s_before_after.mp4`
- 프레임·좌표 audit: `outputs/origin_shift_frame_audit/20261115_161624/frame_audit.csv`
- 원본 RGB frames: `outputs/origin_shift_frame_audit/20261115_161624/rgb_frames/`

## 재현 명령

```bash
cd /home/hayoung/Desktop/ppk/OmniARS_Simulator

# 10 km 자율주행 (현재는 controller 정지 문제 때문에 실패가 재현됨)
scripts/run_crevasse_long_chrono.sh \
  /home/hayoung/isaac-sim/isaac-sim-standalone-5.1.0-linux-x86_64

# 실제 RGB 센서 기반 원점 이동 전후 영상 검증
scripts/run_origin_shift_sensor_video.sh \
  /home/hayoung/isaac-sim/isaac-sim-standalone-5.1.0-linux-x86_64
```

## 다음 단계

1. 장거리 controller가 정지를 지속시키는 조건을 계측한다.
2. 수정 후 같은 10 km route를 다시 실행한다.
3. 기본 750 m/500 m 정책으로 최소 한 번 이상의 재배치를 통과한 뒤, 전역
   trajectory·센서 연속성·완주 여부를 함께 평가한다.
