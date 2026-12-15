# Duckiebot × SO-101 물류 미션 (Isaac Sim 4.5 + ROS 2 Humble)

Duckiebot이 카메라만으로 검은 라인을 따라 적재 구역까지 가서 빨간 정지선에 도킹하면, SO-101이 경로점으로 빨간 큐브를 집어 Duckiebot 적재함에 싣는 통합 미션입니다.
팀 G9 (김동희, 황정원) · 발표자료: [G9_발표자료.pdf](docs/G9_발표자료.pdf) ([pptx](docs/G9_발표자료.pptx))
제출용 시연 영상(57.67 s, 구간별 배속 표시): [g9_demo_57s_final.mp4](videos/g9_demo_57s_final.mp4). 원격조작 구간(19.10~26.70 s)은 실물 leader 시험(T-05) 영상에서 발췌했습니다. v1.0 릴리스의 [g9_demo_57s.mp4](https://github.com/donghee-ai/robotics-final-g9/releases/download/v1.0/g9_demo_57s.mp4)는 이 구간이 가짜 leader 시험(T-04)인 이전 편집본입니다.
데이터셋·ACT 모델: [g9_act_dataset_model.zip](https://github.com/donghee-ai/robotics-final-g9/releases/download/v1.0/g9_act_dataset_model.zip) · 평가 rollout 18회: [g9_eval_rollouts.tar.gz](https://github.com/donghee-ai/robotics-final-g9/releases/download/v1.0/g9_eval_rollouts.tar.gz) (v1.0 릴리스)

> 저장소 루트는 시뮬레이션 파트(R1·R2·R3·R4·R6), `real/`은 실물 SO-101 ACT 파트(R5)입니다. R4는 가짜 leader 신호(T-01~04)와 실물 leader(T-05, 6절)로 시험했습니다.

시연 영상 (`videos/`, 소리 없음, 배속은 화면에 표시)

| 요구사항 | 영상 | 내용 |
|---|---|---|
| 전체 | [g9_demo_57s_final.mp4](videos/g9_demo_57s_final.mp4) | 제출용 편집본: 통합 미션 → R4 실물 leader 원격조작 → R2 라인 끊김 → R3·R6 집기 실패 STOP → R5 실물 ACT(새 위치 b, 15회차) |
| R2 | [R2_A-07_line_gap_FAILED_14s.mp4](videos/R2_A-07_line_gap_FAILED_14s.mp4) | 라인을 40 cm 지운 시행: 라인이 사라지면 전진 없이 탐색한 뒤 FAILED 정지 |
| R3·R6 | [R6_mission_demo_35s.mp4](videos/R6_mission_demo_35s.mp4) | 통합 미션: 주행 → 도킹(LED green) → 경로점 적재 → LED blue, 사람 개입 없음 |
| R6 | [R6_I-05_grasp_fail_STOP_37s.mp4](videos/R6_I-05_grasp_fail_STOP_37s.mp4) | 집기 실패 유도: 빈손 감지 → 재시도 → STOP(LED red) |
| R4 | [R4_T-04_teleop_fake_leader_29s.mp4](videos/R4_T-04_teleop_fake_leader_29s.mp4) | 가짜 leader 신호 추종 (화면 녹화 부하로 실시간의 0.40배, 배속 표시) |
| R4 | [R4_real_leader_teleop_43s.mp4](videos/R4_real_leader_teleop_43s.mp4) | 실물 leader로 Isaac Sim 팔 조작 (T-05, 휴대폰 촬영) |
| R5 | [R5_trial15_b_regrasp_success_31s.mp4](videos/R5_trial15_b_regrasp_success_31s.mp4) | 본평가 15회차, 새 위치 b: 첫 파지를 놓친 뒤 다시 잡아 성공 (손목 카메라) |
| R5 | [R5_trial18_a_grasp_fail_31s.mp4](videos/R5_trial18_a_grasp_fail_31s.mp4) | 본평가 18회차, 새 위치 a: 고정 집게가 큐브에 걸려 파지 실패 (손목 카메라) |

## 1. 시스템 구성

| 항목 | 값 |
|---|---|
| 시뮬레이터 | Isaac Sim 4.5.0 (pip 설치, conda env `robotics_final`, Python 3.10) |
| ROS 2 | Humble (시스템 설치), `ROS_DOMAIN_ID=9`, `rmw_fastrtps_cpp` |
| 실행 PC | Ubuntu 22.04.5, RTX 4070 8 GB |
| 물리 | PhysX, 물리 120 Hz · 렌더 60 Hz, 바닥 마찰 0.9/0.8 |
| 실물 장비 | SO-101 leader/follower (`leader_g9`/`follower_g9`, by-id 시리얼 포트), Jetson (LeRobot 0.7.0 docker, MAXN + `jetson_clocks`), 그리퍼 위 손목 카메라 1대 (640×480, 25 fps, 추가 카메라 없음) |

Duckiebot 모델 (`assets/duckiebot/duckiebot.urdf`, 직접 작성)

| 항목 | 값 |
|---|---|
| 바퀴 반경 r | 0.0318 m |
| 윤거 L | 0.102 m |
| 바퀴 구동 | 속도 drive, kd 1.0 N·m·s/rad, 최대 토크 0.5 N·m. 명령이 0이면 바퀴 각도 유지(브레이크) |
| 뒤 캐스터 | 반경 0.0159 m 구, 마찰 0 |
| 카메라 | 바퀴축 앞 0.067 m, 높이 0.137 m, 아래로 35°, 320×240, 초점 11 mm |
| 적재함 | 바퀴축 뒤 0.055 m, 내부 64 mm, 벽 높이 45 mm |

## 2. 인터페이스 표

| 이름 | 타입 | 발행자 / 서버 | 구독자 / 클라이언트 | 단위·의미 |
|---|---|---|---|---|
| `/clock` | rosgraph_msgs/Clock | Isaac Sim (OmniGraph) | 모든 노드 (`use_sim_time`) | 시뮬레이션 시간 |
| `/duckie/camera/image_raw` | sensor_msgs/Image | Isaac Sim (ROS2CameraHelper) | line_follower, mission_manager | rgb8 320×240, 주행의 유일한 입력 |
| `/duckie/camera/camera_info` | sensor_msgs/CameraInfo | Isaac Sim | — | 내부 파라미터 |
| `/duckie/cmd_vel` | geometry_msgs/Twist | line_follower | duckie_driver (장면 내부) | linear.x m/s, angular.z rad/s (+ 왼쪽 회전) |
| `/duckie/wheel_left_cmd`, `/duckie/wheel_right_cmd` | std_msgs/Float64 | 시험용 (r1_check) | duckie_driver | 바퀴 각속도 rad/s (저수준) |
| `/duckie/wheel_states` | sensor_msgs/JointState | duckie_driver | — | 바퀴 각도 rad, 각속도 rad/s |
| `/duckie_led_control` (서비스) | final_interfaces/SetLed | duckie_driver | mission_manager, r1_check | `color`: red·green·blue·off, 그 밖의 값은 거부 |
| `/duckie/line_status` | std_msgs/String | line_follower | mission_manager, trial_logger | IDLE·SEARCH·FOLLOW·SLOW·ARRIVED·FAILED |
| `/duckie/line_debug` | sensor_msgs/Image | line_follower | save_debug_frames | 라인·정지선 마스크 표시 영상 |
| `/so101/joint_states` | sensor_msgs/JointState | Isaac Sim (ROS2PublishJointState) | so101_waypoints, mission_manager | 6관절 rad |
| `/so101/joint_command` | sensor_msgs/JointState | so101_waypoints (경로점 모드) | Isaac Sim (ArticulationController) | 6관절 목표 rad |
| `/so101/mode` | std_msgs/String (transient_local) | so101_teleop | so101_waypoints | teleop / waypoint. `waypoint`일 때만 경로점 명령 발행 |
| UDP 9870 | JSON | leader_udp_sender (Jetson) | so101_teleop | leader 관절값, LeRobot 단위 (도, gripper 0~100), 50 Hz |
| `/mission/drive_enable` | std_msgs/Bool | mission_manager | line_follower | true: 주행 시작, false: 정지 |
| `/mission/arrived` | std_msgs/Bool | line_follower | mission_manager, trial_logger | 정지선 도킹 완료 (미션당 1회) |
| `/mission/load_cmd` | std_msgs/Bool | mission_manager | so101_waypoints | 적재 시작 |
| `/mission/loaded` | std_msgs/Bool | so101_waypoints | mission_manager, trial_logger | true 적재 완료 / false 집기 실패(재시도 후), 미션당 1회 |
| `/mission/state` | std_msgs/String | mission_manager | trial_logger | WAIT_READY·DRIVING·LOADING·DONE·STOP |
| `/sim/ground_truth/duckie_pose`, `/sim/ground_truth/cube_pose` | geometry_msgs/PoseStamped | duckie_driver | trial_logger **만** | 평가 측정 전용, 주행에 쓰지 않음 |

미션 신호 중복 수신·재실행 방지
- line_follower는 ARRIVED 상태가 되면 `/mission/arrived`를 한 번만 내고 그 뒤로는 정지 명령만 냅니다.
- mission_manager는 상태 기계라 현재 상태에 맞지 않는 신호(DRIVING이 아닐 때 arrived, LOADING이 아닐 때 loaded)는 경고만 남기고 무시합니다.
- so101_waypoints는 동작 중이거나 이미 끝낸 뒤 들어온 `load_cmd`를 무시합니다(미션당 1회).
- LED blue는 `/mission/loaded` true를 받아 DONE으로 바뀔 때만 켭니다. false면 STOP(LED red)입니다.

## 3. 디렉터리 구조

```
robotics_final/
├── setup/            install_env.sh (conda env + isaacsim), env.sh (ROS 2), isaac_python.sh (Isaac 실행용 python)
├── assets/           duckiebot/duckiebot.urdf → .usd, so101/so101.usd, build_assets.py (URDF → USD 변환·drive 게인)
├── third_party/      SO-ARM100 (TheRobotStudio, so101_new_calib.urdf)
├── sim/              mission_scene.py (장면 + ROS 2 브리지 + Duckiebot 드라이버), test_so101_fk.py, layout.json
├── ros2_ws/src/
│   ├── final_interfaces/   srv/SetLed.srv
│   └── final_mission/      line_follower, so101_waypoints, so101_kinematics, mission_manager, trial_logger, r1_check,
│                           launch/mission.launch.py
├── tools/            run_drive_trial.sh, run_arm_trial.sh, run_mission_trial.sh, start/stop_scene.sh, summarize.py,
│                     make_demo_video.py · make_clip.py · make_teleop_clip.py · make_submit_cut.py (영상), gui_shots.py (GUI 창 캡처), probe_*.py (진단용),
│                     omen_r4.sh · leader_direct_udp.py · udp_tap.py · analyze_r4.py · led_relay.py (R4 실물 leader, 6절)
│                     omen.sh · mission_live.sh (OMEN 노트북 Isaac Sim 5.1 컨테이너에서 전체 실행·라이브 시연, 8.1절)
├── real/             실물 R5: record_final_g9.sh (녹화), train_act_colab.ipynb + config/ (학습 설정), eval_act_final_g9.sh (평가), eval_act_final_g9_te.sh (TE 평가),
│                     make_mat.py (큐브 위치 매트), analyze_chunk_boundary.py (행동 묶음 경계 분석), episode_positions.md, eval_record.md
├── calibration_g9/   LeRobot 보정 파일 follower_g9.json, leader_g9.json (실물 팔 g9, 2026-12-04)
├── tests/            test_leader_direct.sh, leader_calib_example.json (R4 실물 leader 송신기 시험)
├── evidence/         R4_T-05/ 실물 leader 시험 기록 (leader·관절 CSV, 패킷 기록, 분석 결과)
├── videos/           제출용 시연 영상과 요구사항별 시연 영상 (맨 위 표)
├── docs/             발표자료 (pptx, pdf)
├── results/          시행별 <id>.json (측정값), <id>_timeline.csv, 노드 로그. 보고서 공식 시험(R1·A·B·I·V·T, 1차 시행은 round1/)만 포함, 발췌는 보고서 부록 A
└── captures/         시행별 카메라 캡처 (overview, top, cell, grasp, duckcam, debug)
```

## 4. Isaac Sim 장면 준비

```bash
sudo apt install python3-opencv python3-numpy    # ROS 2 노드(시스템 python3)용: line_follower가 cv2 사용
bash setup/install_env.sh                         # 1회: conda env robotics_final + isaacsim 4.5.0
git clone https://github.com/TheRobotStudio/SO-ARM100 third_party/SO-ARM100
git -C third_party/SO-ARM100 checkout 141aea7     # 검증에 쓴 커밋 (2026-11-20)
setup/isaac_python.sh assets/build_assets.py      # URDF → assets/duckiebot/duckiebot.usd, assets/so101/so101.usd
source setup/env.sh && cd ros2_ws && colcon build --symlink-install && cd ..
```

Isaac Sim을 처음 import할 때 NVIDIA EULA 동의를 묻습니다. 대화형 터미널에서 직접 동의하거나, 내용을 읽고 동의한다면 `export OMNI_KIT_ACCEPT_EULA=YES`로 미리 설정합니다(SSH 비대화식 실행에서는 질문에 답할 수 없어 멈춥니다).
모든 터미널에서 `source setup/env.sh`를 먼저 실행합니다. ROS 2 환경, `ROS_DOMAIN_ID=9`, 저장소 위치(`ROBOTICS_FINAL_ROOT`, 노드가 `sim/layout.json`과 `results/`를 찾는 기준)를 설정합니다.

장면 실행 (Isaac Sim이 먼저 떠 있어야 노드들이 동작합니다)

```bash
tools/start_scene.sh my_run --start A            # 백그라운드 실행, SCENE_READY가 나오면 준비 끝
setup/isaac_python.sh sim/mission_scene.py --gui --start A   # 화면으로 볼 때
tools/stop_scene.sh
```

`--start`: A·B·C·D (주행 출발 조건, 9절), E (라인 미검출 실패 시험), DOCK (도킹된 상태, R3 단독 시험).
`--save-usd scene.usd`로 장면 USD를 저장할 수 있습니다(저장본: `sim/scene_dock.usd`). GUI는 시작이 느려 `SCENE_WAIT=500 tools/start_scene.sh ... --gui`처럼 대기 시간을 늘립니다. 바닥 라인·정지선은 충돌이 없는 시각 전용 평면입니다.

## 5. Part A: Duckiebot 실행

```bash
source setup/env.sh
ros2 run final_mission r1_check --ros-args -p use_sim_time:=true      # LED 4색, 단일 바퀴, 전진·회전·정지 → results/R1_check.json
ros2 service call /duckie_led_control final_interfaces/srv/SetLed "{color: green}"
ros2 topic pub --once /duckie/wheel_left_cmd std_msgs/msg/Float64 "{data: 4.0}"
ros2 topic pub -r 10 /duckie/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}, angular: {z: 0.0}}"
ros2 run final_mission line_follower --ros-args -p use_sim_time:=true -p autostart:=true
```

라인 추종 (`line_follower.py`): 영상 아래쪽 ROI(행 55~98 %)에서 `gray < 0.55 × 중앙값`(상한 130)을 검은 라인으로 보고, 연결 성분 중 직전 라인 위치에 가장 가까운 덩어리의 중심으로 조향합니다(ω = −2.2·e, v = 0.12·(1 − 0.6|e|)).
빨간 정지선(HSV)이 보이면 0.04 m/s로 감속하고, 정지선 중심이 영상 행 0.87에 오면 정지합니다. 라인이 안 보이면 전진하지 않고 마지막으로 본 쪽으로 제자리 회전하며, 10 s 안에 못 찾으면 FAILED로 정지합니다.

## 6. Part B-1: SO-101 시뮬레이션 실행

관절 (`so101_new_calib.urdf`, `/so101/joint_command`의 순서, 단위 rad)

| 순서 | 관절 | 하한 | 상한 | 비고 |
|---|---|---|---|---|
| 1 | shoulder_pan | −110° | 110° | + 방향이면 끝점이 −y 쪽 |
| 2 | shoulder_lift | −100° | 100° | |
| 3 | elbow_flex | −96.8° | 96.8° | |
| 4 | wrist_flex | −95° | 95° | |
| 5 | wrist_roll | −157.2° | 162.8° | |
| 6 | gripper | −10° | 100° | −10° 닫힘, 80° 열림(사용값) |

position drive kp 30 N·m/rad, kd 1.5, 최대 토크 3 N·m (STS3215 정지 토크 기준).

```bash
tools/run_arm_trial.sh B-01                       # 도킹 장면 + so101_waypoints(run_on_start) + trial_logger
ros2 run final_mission so101_waypoints --ros-args -p use_sim_time:=true    # load_cmd를 기다림
ros2 topic pub --once /mission/load_cmd std_msgs/msg/Bool "{data: true}"
```

원격조작 (R4) — leader arm이 연결된 Jetson과 Isaac Sim PC가 같은 네트워크에 있어야 합니다.

```bash
# Jetson (LeRobot 0.7.0 환경, leader는 lerobot-calibrate로 보정된 상태)
python tools/leader_udp_sender.py --port /dev/ttyACM0 --id leader_g9 --host <Isaac Sim PC IP>
# Isaac Sim PC (장면 실행 중): 켜면 /so101/mode = teleop, Ctrl+C로 끄면 waypoint로 돌아감
ros2 run final_mission so101_teleop --ros-args -p signs:="[1.0, 1.0, 1.0, 1.0, 1.0]" -p offsets_deg:="[0.0, 0.0, 0.0, 0.0, 0.0]"
# 실물 없이 시험: tools/run_teleop_test.sh T-01 → python3 tools/analyze_teleop.py T-01 (가짜 leader로 추종 오차·지연·끊김 처리)
```

실물 leader를 Isaac Sim PC에 USB로 직접 꽂는 경우 (T-05, 안내서 FAQ Q8). LeRobot 없이 서보 버스를 직접 읽는 `tools/leader_direct_udp.py`가
`calibration_g9/leader_g9.json`으로 LeRobot과 같은 단위의 패킷을 같은 UDP 포트로 보내므로 `so101_teleop`은 그대로 씁니다.
T-05는 실습실 노트북(OMEN, RTX 5070 Laptop)의 Isaac Sim 5.1 컨테이너(`rospider-env:isaac`)에서 같은 장면과 같은 ROS 2 노드로 했습니다.

```bash
tools/omen_r4.sh up [--gui]            # 컨테이너 g9-r4 시작, ros2_ws 빌드, 장면(DOCK) 시작
tools/omen_r4.sh teleop                # so101_waypoints + so101_teleop (mode → teleop)
tools/omen_r4.sh measure 60 real       # leader 송신 + 패킷 기록 + 관절 기록 60 s → tools/analyze_r4.py 분석 (results/r4_real_*)
tools/omen_r4.sh stop-teleop           # mode → waypoint
tools/omen_r4.sh down
# 하드웨어 없이 송신기만 시험: tests/test_leader_direct.sh (가짜 서보 버스 tools/fake_servo_bus.py)
```

Isaac Sim 5.x(Python 3.11)에서는 Humble(3.10)로 빌드한 `final_interfaces`를 불러올 수 없어, 장면이 `/duckie/led_color` 토픽을 받고
`tools/led_relay.py`(시스템 Python)가 `/duckie_led_control` 서비스를 대신 엽니다. `mission_scene.py --light`는 Duckiebot·센서 카메라를 꺼서 노트북 GPU에서 팔만 빠르게 돌립니다.

T-05 결과 (`evidence/R4_T-05/`, 60 s, 관절을 하나씩 크게 움직임): 부호·영점은 기본값(signs 모두 +1, offsets 0)으로 여섯 관절 모두 leader와 같은 방향으로 움직였습니다.
leader 패킷 49.8 Hz, 손실 0, 0.3 s 끊김 0회. 지연은 leader → 명령 20 ms, 명령 → Isaac 관절각 590 ms(이 노트북에서 관절 상태가 7.9 Hz로 나옴).
시간차 610 ms를 보정한 뒤 leader 값 → Isaac 관절각 RMS 0.76~5.04°(관절별 표는 `evidence/R4_T-05/r4_real_analysis.txt`).

변환: 몸체 q = sign·θ_deg·π/180 + offset, gripper q = (−10° + 110°·G/100)·π/180 (LeRobot leader: 몸체 도, 0 = 가동 범위 중앙, gripper 0~100).
URDF 한계로 자르고 관절당 2 rad/s로 제한, 0.3 s 동안 패킷이 없으면 명령 중단. **관절별 부호(`signs`)와 gripper 양 끝은 실물 leader를 움직여 Isaac 팔이 같은 방향으로 움직이는지 보고 정합니다.**
모드: `/so101/mode`(latched). 경로점 노드는 waypoint일 때만 명령하고, teleop 중 `load_cmd`는 거부, 적재 도중 teleop으로 바뀌면 중단합니다.

경로점: home → pre_grasp(큐브 위 6 cm) → grasp → close → lift(8 cm) → transit → pre_place → release → retreat → home.
각 경로점은 직접 작성한 FK/IK(`so101_kinematics.py`, Isaac과 4자세 0.00 mm 일치)로 한 번 계산하고, 관절 공간에서 3차 보간(경로점마다 속도 0)으로 이동합니다. 계산된 표는 `sim/waypoints_table.txt`에 저장됩니다.
gripper_frame_link가 고정 집게 쪽에 있어 목표점을 큐브 중심보다 20 mm 안쪽(`grasp_inset`), 6 mm 아래(`grasp_dz`)로 둡니다.
집기 확인(관절 센서만 사용): 들어 올린 뒤 gripper 각이 −0.6° 미만이면(큐브를 물면 약 +4°, 비면 닫힘 목표 −5.7°) 처음부터 1회 재시도하고, 그래도 비면 home으로 돌아가 `/mission/loaded false`를 보냅니다.

## 7. Part B-2: 실물 SO-101 ACT

작업대: 상자는 왼쪽에 고정, 큐브 위치는 `real/make_mat.py`로 인쇄한 매트의 학습 위치 ①~⑥(두 줄)과 평가 전용 새 위치 a·b(두 줄 사이)입니다. 좌표는 `real/episode_positions.md`에 있습니다.

```bash
# 0) 보정 (Jetson, LeRobot 0.7.0 컨테이너) — 포트는 재부팅마다 바뀌는 ttyACM 대신 /dev/serial/by-id 사용
lerobot-calibrate --robot.type=so101_follower --robot.port=<follower by-id> --robot.id=follower_g9
lerobot-calibrate --teleop.type=so101_leader --teleop.port=<leader by-id> --teleop.id=leader_g9
# 1) 녹화: 20 에피소드 × 20 s, 리셋 10 s, 25 fps, 손목 카메라 1대 (녹화 창에 키 입력 금지: ←/→/Esc가 재녹화·다음·종료로 처리됨)
bash real/record_final_g9.sh
# 2) 학습: 1·4·7번을 다시 찍은 3개로 바꾼 so101_final_g9_v2(20개, 9,998프레임)로 ACT 100,000 step (batch 8, seed 1000)
#    Colab: real/train_act_colab.ipynb (20k), 100k는 fm PC에서 같은 설정으로 실행. 설정 전체는 real/config/train_config.json
lerobot-train --config_path=real/config/train_config.json
# 3) 평가: 100k checkpoint, 제한 시간 40 s, 리셋 7 s, 한 회차씩 실행 (rollout은 데이터셋으로 저장)
CK=100000 T=40 R=7 N=1 TAG=main bash real/eval_act_final_g9.sh
# 4) 분석: 행동 묶음(100 = 4 s) 경계의 관절 목표 변화량 (rollout을 real/backup/에 풀어 둔 뒤)
python real/analyze_chunk_boundary.py
```

| 데이터셋 요약 (so101_final_g9_v2) | ① | ② | ③ | ④ | ⑤ | ⑥ | a·b | 합계 |
|---|---|---|---|---|---|---|---|---|
| 유효 에피소드 | 4 | 3 | 4 | 3 | 3 | 3 | 0 (평가 전용) | 20 |

본평가 결과: 학습 위치 8/12, 새 위치 2/6, 전체 10/18 (40 s 안에 상자에 놓고 그리퍼가 떨어지면 성공). 회차별 기록과 제외·무효 기준은 `real/eval_record.md`.

개선 시도 (temporal ensembling, 매 tick 추론): 같은 100k·40 s 조건에서 `--policy.temporal_ensemble_coeff=0.01 --policy.n_action_steps=1`만 바꿔
①~⑥ⓐⓑ에 1회씩 8회 실행 → 4/8 (학습 위치 4/6, 새 위치 0/2). 위치마다 1회라 본평가와 우열은 판단하지 않았습니다. 매 tick 추론에서도 루프 24.5~25.0 Hz.
첫 닫힘 1 s 뒤 그리퍼 값은 성공 17.9~18.1, 실패 11.9~13.7로 본평가와 같이 갈렸습니다. 회차별 기록은 `real/eval_record.md`의 "개선 시도 1 재시험".

```bash
CK=100000 T=40 R=7 N=1 TAG=imp2 bash real/eval_act_final_g9_te.sh
```
데이터셋·모델 다운로드: 맨 위 v1.0 릴리스 링크. zip 안의 `checkpoints/100000/pretrained_model/`을 `--policy.path`로 씁니다.

## 8. 통합 미션 실행

```bash
tools/start_scene.sh I-01 --start A                              # 1) Isaac Sim 장면
ros2 launch final_mission mission.launch.py trial_id:=I-01       # 2) 노드 전체 (이후 사람 개입 없음)
```

mission_manager 상태 기계: WAIT_READY(카메라·팔 상태·LED 서비스 확인, LED off) → DRIVING(`drive_enable`) → `/mission/arrived` → LOADING(LED green, `load_cmd`) → `/mission/loaded` → DONE(LED blue).
라인 FAILED, 주행 120 s 초과, 적재 60 s 초과, 집기 실패(`loaded false`) 시 STOP(LED red, 주행 중지).
한 번에 실행하려면 `tools/run_mission_trial.sh I-01 A`, 시연 영상은 `tools/run_mission_trial.sh I-demo A --video-cam over,duckcam,cell` 뒤 `setup/isaac_python.sh tools/make_demo_video.py I-demo`, 집기 실패 시험은 `LAUNCH_ARGS="grasp_inset:=0.0" tools/run_mission_trial.sh I-05 A`.

영상 정리 (모두 `setup/isaac_python.sh`로 실행, 결과는 `captures/` 아래):
- 시행 하나의 짧은 영상: `tools/make_clip.py A-07 --since "YYYY-MM-DD HH:MM" --inset duckcam --state line_status --title "..." --event "9.5=..."` (`--since`: 같은 ID로 다시 돌린 경우 새 프레임만 쓰기 위한 시각)
- R4 원격조작 영상: `tools/run_teleop_test.sh T-04 --capture-dir captures/T-04 --video-fps 10 --video-cam cell` 뒤 `tools/make_teleop_clip.py T-04`. 녹화하면 시뮬이 실시간의 약 0.4배로 느려지므로 화면에 배속을 표시하고, 추종 수치는 녹화 없이 잰 값을 씀
- 제출용 시뮬 구간 컷 (구간 발췌, 배속 표시): `tools/make_submit_cut.py`

### 8.1 라이브 시연 (OMEN 노트북, Isaac Sim 5.1 컨테이너)

발표장 노트북(OMEN)에서는 `tools/omen.sh`가 컨테이너 `g9-r4`(이미지 `rospider-env:isaac`) 안에서 같은 장면·노드를 실행한다. 화면 앞 터미널에서(SSH 아님) 한 줄씩 실행한다.

```bash
cd ~/g9_r4 && GUI=1 NOCAP=1 tools/omen.sh scene A --render-hz 30 --viewport 960x540   # ① 장면 (약 15 s, SCENE_READY)
cd ~/g9_r4 && tools/omen.sh go LIVE-$(date +%H%M)                                       # ② 통합 미션 (실제 약 45 s)
cd ~/g9_r4 && tools/omen.sh teleop && tools/omen.sh leader /dev/serial/by-id/usb-1a86_USB_Single_Serial_5AAF220055-if00 calibration_g9/leader_g9.json
                                                                                        # ③ R4 원격조작 (Ctrl+C까지)
cd ~/g9_r4 && tools/omen.sh stop                                                        # 끝
```

- `go`는 이미 떠 있는 장면에서 미션만 실행한다(창 유지). 큐브가 이미 적재함 안이면 ①부터 다시 한다.
- 시연용 옵션은 모두 기본값을 바꾸지 않으며, 시뮬레이션 시간 기준 결과는 같다(12-14 OMEN 시험, 미션 시뮬 31.4~31.5 s, 큐브 적재, 도킹 오차 1.2 mm 이하).
  - `NOCAP=1`: 프레임 저장을 끄고, 저장용 카메라 4대(overview·top·cell·grasp)를 만들지 않는다. Duckiebot 전방 카메라(ROS 토픽)는 그대로.
  - `--render-hz 30`: 렌더링 60 → 30 Hz. 전방 카메라는 원래 30 Hz로 발행하므로(`frameSkipCount`) 라인 추종 입력은 같다.
  - `--viewport 960x540`: GUI 렌더 해상도(기본 1600x900). GUI가 켜져 있으면 메인 스레드가 프레임마다 화면 렌더를 기다리는 것이 병목이었다(GUI 없이 2.08배, GUI 1600x900 0.58배, 960x540 0.85배 실시간).
  - 미션 실제 시간(OMEN, GUI): 기본 약 118 s(다른 팀 Isaac이 함께 돌던 때) → `NOCAP` 85 s → `--render-hz 30` 55 s → `--viewport 960x540` 43 s.
- `--no-vsync`, `--hide-ui`도 있으나 속도 차이가 없었다(0.58배 그대로).

## 9. 시험 방법

측정은 `trial_logger`가 ground truth로 합니다(주행 입력에는 쓰지 않음). 결과는 `results/<ID>.json`.
도킹 허용 범위: 적재함 내부 반폭 32 mm − 큐브 반폭 12.5 mm = 19.5 mm.

| ID | 초기 조건 | 기대 동작 |
|---|---|---|
| R1 | 장면 A, `r1_check` | LED 3색 전환·잘못된 색 거부, 좌우 바퀴 단독 구동, 전진·회전·정지, 영상 수신 |
| A-01 | 출발 A: 라인 위, 라인 방향 | 직선 → 곡선 → 직선 추종, 정지선 도킹 |
| A-02 | 출발 B: 라인 위 5 cm 앞, 12° 틀어짐 | 방향 보정 후 도킹 |
| A-03 | 출발 C: 라인 옆 2.5 cm, −10° 틀어짐 | 라인으로 복귀 후 도킹 |
| A-04 | 출발 D: 라인 옆 12 cm, 라인과 직각 | 처음에 라인이 안 보임 → 전진 없이 회전 탐색 → 추종 → 도킹 |
| A-05 | 출발 E: 라인에서 0.45 m, 반대 방향 | 전진 없이 탐색, 10 s 뒤 FAILED 정지 |
| B-01~03 | DOCK, 같은 조건 3회 | 큐브를 적재함 안에 적재 |
| I-01~03 | 출발 A, `mission.launch.py` | 1~5단계 무개입 완료, LED off → green → blue |
| I-04 | 출발 E, `mission.launch.py` | 라인 FAILED → STOP, LED red, 팔 동작 없음 |
| I-05 | 출발 A, `grasp_inset:=0.0` (집기 실패 유도) | 도킹 → LOADING → 집기 확인 EMPTY → 재시도 → EMPTY → home, STOP, LED red (blue 켜지지 않음) |
| A-06 | 출발 A, `SCENE_ARGS="--line-gap=-0.30:-0.24"` (6 cm 끊김) | 끊긴 곳 너머 라인을 보고 계속 주행, 도킹 |
| A-07 | 출발 A, `SCENE_ARGS="--line-gap=-0.40:0.00"` (40 cm 끊김) | 라인이 사라지면 전진 없이 탐색, FAILED 정지 |
| T-01 | DOCK, `tools/run_teleop_test.sh` (가짜 leader) | 추종 오차·지연, 끊김 시 유지, 모드 전환, teleop 뒤 경로점 적재 |
| T-05 | DOCK, `tools/omen_r4.sh measure` (실물 leader USB 직결) | 관절별 방향 일치, 추종 오차·지연, 패킷 손실 |

## 10. 팀원 및 역할

| 팀원 | 담당 역할 (산출물) | 기여도 |
|---|---|---|
| 김동희 | 경로점·역기구학(`so101_kinematics.py`, `so101_waypoints.py`), 원격조작(`so101_teleop.py`, `tools/leader_udp_sender.py`, `tools/leader_direct_udp.py`, 실물 leader 시험 T-05), 실물 시연 녹화와 ACT 학습(`real/`), 보고서 | 50 % |
| 황정원 | Duckiebot 모델(`assets/duckiebot/duckiebot.urdf`), 라인 추종(`line_follower.py`), 통합 미션(`mission_manager.py`), 발표자료(`docs/`) | 50 % |

표는 각 팀원이 주로 맡은 작업입니다. 두 사람은 실물 시연 20개를 녹화하고 본평가 18회를 진행했으며, 관절 기록과 영상을 함께 분석하고 보고서와 발표자료를 검토했습니다.
합계 100 %. 두 팀원은 위 기여도에 동의합니다.
