# FabGuard: 제26회 한국지능로봇경진대회 모션 플래닝 (SMART 양팔 로봇)

| 항목 | 내용 |
|---|---|
| 대회 | 제26회 한국지능로봇경진대회, 지능로봇 부문 |
| 주최 | 한국로봇융합연구원 |
| 출품작 | **FabGuard** (팀 SMART, 동양미래대 로봇자동화공학부) |
| 기간 | 2026-07-17 참가 신청 → 08-24 개발계획서 제출 → 09-04 ~ 09-06 본선 |
| 결과 | **장려상** (2026-09-06) |
| 담당 | domon: 모션 플래닝 (MoveIt 2 설정, IK/경로 계획 노드, 모션 라이브러리, 테이블 → Octomap 장애물, 작업영역 안전 메시) |

FabGuard는 공장을 순찰하다 가스를 감지하면 운영자 승인을 받은 뒤 양팔로 밸브를 잠그고 배관을 교체하는 로봇입니다.
이 저장소에는 그중 **팔을 움직이는 부분**(URDF, MoveIt 2 설정 3종, MoveIt을 구동하는 Python 노드, 인식 → Octomap 패키지)만 들어 있습니다.
순찰(Nav2), Gemini function-calling 기반 운영자 승인, 하드웨어 드라이버는 팀원 담당이라 포함하지 않았습니다.

---

## 1. 로봇 구성

| 부위 | 구성 (URDF `smart`, 2026-08-29) |
|---|---|
| 베이스 | `base_link`, 바퀴 `left_joint`/`right_joint` (continuous), 2D 라이다 `lidar_link` |
| 허리 | `spine_joint` 직동 리프트 (0 ~ 0.25 m, 09-02 URDF는 0.22 m) |
| 머리 | `head_joint` (±1.047 rad) + RealSense D435i (`D435i_joint`, fixed) |
| 팔 | 좌/우 각 7-DOF: `shoulder_joint1/2`, `elbow_joint`, `arm_joint`, `wrist_joint1/2/3`, TCP는 `L_end_link`/`R_end_link` |
| 그리퍼 | 좌/우 2지 평행 그리퍼 (직동 2축 × 2) |
| 합계 | 링크 27, 조인트 26, 가동 조인트 22 (revolute 15, prismatic 5, continuous 2) |

- **MoveIt 그룹**: `left_arm`/`right_arm` (허리 + 팔 7축 = 8축), `dual_arm` (허리 + 양팔 14축 = 15축), `left_gripper`, `right_gripper`, `head_group`. 가상 조인트는 `world → base_link` (fixed).
- **ros2_control**: `mock_components/GenericSystem` (FakeSystem) 20축. 컨트롤러는 `dual_arm_controller` (JTC, 15축), `left/right_gripper_controller`, `head_group_controller`, `joint_state_broadcaster`.
- **IK 솔버**: 세 설정 모두 TRAC-IK (`solve_type: Distance`). KDL을 쓰는 설정은 없습니다.
- **ROS 2**: Jazzy (Ubuntu 24.04, Python 3.12) 기준입니다. `ompl_planning.yaml`이 Jazzy 형식(`planning_plugins`, `default_planning_request_adapters/...`)으로 되어 있고, 남아 있는 `.pyc`도 cpython-312입니다. `angle_solver.py`는 더 오래된 스크립트라 주석에 Humble이라고 적혀 있습니다.

### 내 역할 (domon)
- MoveIt Setup Assistant로 `smart_moveit_config`를 생성하고, 플래너만 바꾼 `smart_star_moveit_config` (RRT\*)와 `smart_prm_moveit_config` (LazyPRM\*)를 파생시켜 튜닝했습니다.
- `MoveGroup` 액션을 직접 호출하는 IK/경로 노드(`scripts/ik_solver*.py`)를 작성했습니다. 기능: TCP 목표 IK 이동, Pilz LIN 직선 이동, Pilz CIRC 원호 이동(밸브 회전), 관절 공간 이동, 허리 높이 이동, 컨트롤러 전환, 그리퍼 개폐, RViz 마커, PlanningScene 박스 장애물.
- 모션 라이브러리(`hello`, `hello2`, `chicken`, `bad` 제스처)를 YAML 키프레임으로 작성했습니다.
- D435i 점군에서 YOLO 세그멘테이션으로 책상 영역만 걸러 MoveIt Octomap 입력(`/smart/desk/points`)으로 보내는 패키지(`smart_perception`)를 만들었습니다.
- 좌/우 팔 작업영역 안전 메시(`workspace/*.stl`)를 만들었습니다.

---

## 2. 폴더 구조

| 경로 | 내용 |
|---|---|
| `src/smart/` | URDF 패키지 (2026-08-29, 메시 포함). 세 MoveIt 설정이 `$(find smart)/urdf/smart.urdf`로 참조합니다 |
| `src/smart_moveit_config/` | 기본 설정: TRAC-IK + OMPL 기본 플래너, 속도 배율 0.1, 400 Hz, **모션 라이브러리 4종** |
| `src/smart_star_moveit_config/` | OMPL **RRT\*** 설정, 배율 1.0, 관절 한계 상향, 150 Hz |
| `src/smart_prm_moveit_config/` | OMPL **LazyPRM\*** (+ `dual_arm`용 RRTConnect), IK timeout 0.06 s. **이 대회의 최종 설정** |
| `src/smart_perception/` | YOLO 책상 점군 필터(`table_cloud_filter`), 점군 전달 노드(`table_octomap`), RealSense + MoveIt launch |
| `scripts/ik_solver_0831_dd.py` | **최종 IK/모션 노드** (LazyPRM\*, attention 초기 자세, 실패 원인 상세 로그, 마커, CIRC 밸브 회전, `play_motion`) |
| `scripts/ik_solver_prm.py` | LazyPRM\* 버전 (08-31), 책상 장애물 + standby → IK → LIN → CIRC 시나리오 |
| `scripts/ik_solver.py` | RRT\* 버전 (마커, ObstacleManager 포함). 08-29 기본본은 `history/` |
| `scripts/ik_solver_node.py` | 기본 버전 (RRTConnect, 마커/장애물 없음) |
| `scripts/angle_solver.py` | 관절 각도 목표를 MoveIt으로 계획/실행 (컨트롤러 자동 전환) |
| `scripts/attention_mov.py` | 양팔 attention(차렷) 자세로 이동 |
| `scripts/table_octomap.py` | 단독 실행용 YOLO 책상 마스크 → 점군 노드 (08-20) |
| `workspace/` | 좌/우 팔 작업영역 안전 메시 `workspace_{left,right}_safe.stl` (08-30) |
| `history/` | 이전 스냅샷과 팀원이 대신 업로드한 사본 (`COLCON_IGNORE` 있음, 빌드 제외) |
| `docs/SOURCES.md` | 파일별 출처, 소유, 날짜, 차이 메모 |

---

## 3. 플래너 3종 비교

세 패키지는 같은 URDF/SRDF(그룹, 충돌 행렬)를 쓰고, 플래너와 속도/IK 파라미터만 다릅니다.

| | `smart_moveit_config` | `smart_star_moveit_config` | `smart_prm_moveit_config` |
|---|---|---|---|
| 날짜 | 08-29 (모션은 09-05) | 08-30 | 08-30 (최종) |
| IK | TRAC-IK, res 0.005, timeout 0.05 s | TRAC-IK, res 0.05, timeout 0.04 s, attempts 10 | TRAC-IK, res 0.05, **timeout 0.06 s**, attempts 10 |
| OMPL | `ompl_planning.yaml` 없음 → `moveit_configs_utils` 기본 (RRTConnect) | **RRT\*** (`goal_bias 0.05`, `delay_collision_checking`) | **LazyPRM\*** 기본, `dual_arm`은 RRTConnect도 선택 가능 |
| 속도/가속 배율 | 0.1 / 0.1 | 1.0 / 1.0 | 1.0 / 1.0 |
| 관절 속도/가속 한계 | 전 관절 1.0 | 어깨·팔꿈치·머리 2, `arm_joint`·손목 4, 그리퍼 5, 허리 0.3 (rad/s, m/s) | star와 같음 |
| 컨트롤러 주기 | 400 Hz | 150 Hz | 150 Hz |
| 짝이 되는 노드 | `ik_solver_node.py` (RRTConnect) | `ik_solver.py` (RRT\*) | `ik_solver_prm.py`, `ik_solver_0831_dd.py` (LazyPRM\*) |

- **RRTConnect (기본)**: 양방향 트리라 해를 빨리 찾지만 최적화를 하지 않아 같은 목표라도 경로가 매번 달라집니다.
- **RRT\***: 주어진 계획 시간 동안 경로 비용을 계속 줄이는 점근 최적 플래너입니다. star 패키지는 기본 설정 대비 속도/가속 배율(0.1 → 1.0)과 관절 한계를 함께 올렸습니다.
- **LazyPRM\***: 로드맵을 만들어 재사용하고 충돌 검사는 해 경로 위에서만 늦게 합니다. 같은 작업 공간에서 반복 계획하는 밸브 작업에 맞고, 마지막 노드(`ik_solver_0831_dd.py`)가 이 설정을 씁니다. prm 패키지는 IK timeout을 0.04 → 0.06 s로 늘렸고, `dual_arm`에는 RRTConnect를 대체 플래너로 추가했습니다.
- 직선/원호 구간은 OMPL이 아니라 **Pilz** (`LIN`, `CIRC`)로 계획합니다. Pilz 파이프라인 파일은 패키지에 없어서 `moveit_configs_utils` 기본 설정에서 불러옵니다.

---

## 4. 밸브 회전 동작 (`move_c`)

`ik_solver_prm.py`의 `main()` 시나리오입니다. 좌표는 `base_link` 기준이고 오른팔을 씁니다. `ik_solver_0831_dd.py`에도 같은 함수들이 있고, 이 시나리오는 `main()`에 주석으로 남아 있습니다.

1. **장애물 등록**: `ObstacleManager.add_box("desk", (2.0, 0.5, 0.11), (0.0, -0.2, 0.63))`로 책상을 PlanningScene에 추가합니다.
2. **standby**: `joint_move`로 `dual_arm`을 대기 자세로 보냅니다.
3. **접근**: `ik_plan_excute((-0.2, -0.1, 1.0))`. x < 0이면 오른팔을 자동 선택하고 기본 자세는 `RIGHT_RPY`입니다. 위치 허용오차는 1 cm 박스, 자세 허용오차는 ±2°이며 LazyPRM\*로 계획합니다.
4. **직선 진입**: `linear_move(goal=(-0.2, -0.2, 1.0))`. Pilz `LIN`으로 −Y 방향 10 cm 직선 이동합니다.
5. **회전**: `move_c(center_angle_deg=0, turn_angle_deg=-90)`.
   - 원 중심을 TCP에서 `ARC_RADIUS = 0.07 m` 떨어진 곳에 자동 계산합니다 (`center_angle` 0°는 −Z 방향, +X 쪽이 양수).
   - `make_arc_waypoints()`가 `base_link` Y축 기준 원호 waypoint 40개를 만들고, TCP 자세도 같은 각도만큼 회전시켜 TCP와 회전 중심의 정렬을 유지합니다.
   - 실제 계획은 Pilz `CIRC`입니다. 원 중심은 `path_constraints`의 `primitive_pose`로만 넘깁니다. primitive까지 넣으면 `ValidateSolution`이 원호상의 점을 모두 거부합니다.
   - 계획한 원호는 RViz `/ik_markers`에 파란 점으로 표시합니다.
6. 09-05 버전(`ik_solver_0831_dd.py`)에서 바뀐 점:
   - `start=None`이면 현재 오른팔 TCP pose를 원호 시작점으로 씁니다.
   - `turn_rpy()`로 TCP 위치는 유지하고 Y축 자세만 돌릴 수 있습니다.
   - MoveIt 실패 시 에러 코드 이름, 궤적 시간 단조성, NaN 여부를 로그로 남깁니다.

## 5. 모션 라이브러리 (`src/smart_moveit_config/config/motion_library/`)

키프레임 YAML의 형식은 `joints` (허리 + 양팔 14축 = 15개, `dual_arm_controller` 순서)와 `points[].time/positions` (rad, m)입니다.
`play_motion(name)`은 이 키프레임을 MoveIt을 거치지 않고 `dual_arm_controller/follow_joint_trajectory`로 바로 보냅니다.

| 모션 | 키프레임 | 길이 | 내용 |
|---|---|---|---|
| `hello` | 5 | 14 s | 왼팔을 들어(`L_shoulder_joint1` −2.27 rad) 팔꿈치·손목 4축을 왕복시키며 손 흔들기, 허리 0.235 m 고정 |
| `hello2` | 7 | 19 s | 양팔을 올리고 `arm_joint`(±1.9 rad)를 왕복, 허리 0.206 ↔ 0.236 m, 그리퍼 4축도 포함 (19축) |
| `chicken` | 7 | 15 s | 양팔 대칭으로 `shoulder_joint2`(±1.22 rad)와 `wrist_joint2`를 왕복, 허리 0.185 ↔ 0.235 m |
| `bad` | 17 | 17 s | 오른팔 `R_elbow_joint`를 −0.54 ↔ −1.05 rad로 15회 왕복하면서 허리를 0.235 → 0.145 m로 단계적으로 내림 (09-05 작성) |

`smart_prm_moveit_config`와 `smart_star_moveit_config`에도 `hello.yaml` 초기본(08-30)이 있습니다. `ik_solver_prm.py`는 prm 패키지의 것을 읽습니다.

## 6. 인식 → Octomap (`src/smart_perception/`)

- `table_cloud_filter` (08-20): D435i 컬러 영상과 정렬된 점군을 동기화합니다. 기본 모드(`filter_mode: quadrilateral`)는 OpenCV 윤곽선의 원형도와 꼭짓점으로 각진 물체만 남기고 공처럼 둥근 물체는 제외합니다. `filter_mode: yolo`는 YOLO11n-seg `desk` 마스크를 씁니다. 결과를 `/smart/desk/points`로 발행합니다.
- `table_octomap` (08-22): 분할 없이 전체 점군을 `/smart/desk/points`로 넘기는 단순 버전입니다. `realsense_rviz.launch.py`가 이 노드를 띄웁니다.
- `scripts/table_octomap.py` (08-20): YOLO `dining table/table/desk` 마스크로 점군을 자르는 단독 실행 버전입니다.
- MoveIt 쪽 설정(`PointCloudOctomapUpdater`, `/smart/desk/points`, 해상도 0.02 m, `max_range 1.6`)은 `history/2026-08-25_smart_moveit_config_teammate-uploaded/.../sensors_3d.yaml`에만 남아 있습니다. 아래 알려진 문제 2번을 참고하세요.

---

## 7. 버전 계보

| 날짜 | 변경 |
|---|---|
| 06-01 | `angle_solver.py` (관절 목표 계획). 포함된 파일은 06-01 백업본과 같음 |
| 08-02 | `attention_mov.py` 초기본 (Drive `MECA/`), 부품 메시 일부 (`history/2026-08-02_meshes_drive-misc`) |
| 08-18 ~ 08-25 | 초기 `smart_moveit_config` (TRAC-IK, 데스크 Octomap 센서, Gazebo launch). 팀원 업로드 사본만 남음 |
| 08-20 | `smart_perception` (YOLO 책상 필터), `table_octomap.py` |
| 08-24 | 개발계획서 제출. 이 시점 URDF (팀원 업로드 사본) |
| 08-29 | URDF `smart` 패키지 (가동 22축), `smart_moveit_config` (Setup Assistant 생성), `ik_solver.py` 기본본 (`history/2026-08-29_ik_solver`) |
| 08-30 | `smart_star_moveit_config` (RRT\*) → `smart_prm_moveit_config` (LazyPRM\*), 작업영역 안전 메시 |
| 08-31 | `smart_base` (SolidWorks에서 다시 출력, 회전 관절 모두 continuous), `ik_solver_prm.py` 21:38, `ik_solver_0831_dd.py` 21:57 |
| 09-02 | 최종 URDF: 왼팔 손목3/엔드/그리퍼 메시와 조인트 원점·축·범위 변경, Nav2 통합 프레임(`nav_base_link`, `laser_frame`, `imu_link`, `camera_link`) 추가, 바퀴 fixed, 허리 상한 0.25 → 0.22 m, 관절 한계 소수 둘째 자리로 정리 (`history/2026-09-02_smart_urdf_final`) |
| 09-05 | 본선 중: 모션 라이브러리 `hello`/`hello2`/`chicken`/`bad`, `ik_solver_0831_dd.py` 최종 (`turn_rpy`, 실패 진단, `play_motion("bad")`) |
| 09-06 | 장려상 |

---

## 8. 실행 방법

```bash
# ROS 2 Jazzy + MoveIt 2 + TRAC-IK + ros2_control
sudo apt install ros-jazzy-moveit ros-jazzy-trac-ik-kinematics-plugin \
                 ros-jazzy-ros2-control ros-jazzy-ros2-controllers
source /opt/ros/jazzy/setup.bash

cd smart-2026-intelligent-robot          # 저장소 루트를 워크스페이스로 사용 (history/는 COLCON_IGNORE)
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash

# 1) MoveIt + RViz (mock 하드웨어)
ros2 launch smart_prm_moveit_config demo.launch.py      # 최종 LazyPRM*
#   ros2 launch smart_star_moveit_config demo.launch.py # RRT*
#   ros2 launch smart_moveit_config demo.launch.py      # 기본(RRTConnect) + 느린 배율

# 2) 다른 터미널에서 노드 실행 (각 파일의 main()에 시나리오가 하드코딩되어 있음)
source install/setup.bash
python3 scripts/ik_solver_0831_dd.py    # attention 자세 → play_motion("bad")
python3 scripts/ik_solver_prm.py        # 책상 장애물 → standby → IK → LIN → CIRC(-90°)

# 3) 인식 (실물 D435i 필요)
pip install ultralytics                 # yolo11n-seg.pt 는 저장소에 없음, 실행 위치에 두거나 model:=<경로>
ros2 launch smart_perception table_segmentation.launch.py
ros2 launch smart_perception realsense_rviz.launch.py   # RealSense + smart_moveit_config demo + table_octomap
```

- 노드는 `/move_action`, `/controller_manager/*`, `/dual_arm_controller/follow_joint_trajectory`가 떠 있어야 동작합니다.
- 모션 YAML은 `get_package_share_directory("smart_moveit_config")`에서 찾으므로 `colcon build` 후 `source install/setup.bash`가 필요합니다.

---

## 9. 알려진 문제와 빠진 것

1. **`src/smart`는 08-29 URDF입니다.** 세 설정의 SRDF는 이 URDF로 생성되었고 조인트/링크 이름이 모두 일치합니다(자동 검사 완료).
   - 대회 최종 URDF(09-02)는 `history/2026-09-02_smart_urdf_final/`에 있습니다. `urdf/`, `meshes/visual/`을 `src/smart/` 위에 덮어쓰면 됩니다.
   - 09-02 URDF도 조인트 이름은 같습니다. 다만 Nav2 통합용으로 루트가 `nav_base_link`로 바뀌어 SRDF 가상 조인트 `world → base_link`와 맞지 않습니다. MoveIt은 이 가상 조인트를 경고와 함께 건너뛰고, `static_virtual_joint_tfs`가 내보내는 `world → base_link` TF는 RSP의 `nav_base_link → base_link`와 부모가 겹칩니다.
   - 그래서 데모용으로는 08-29를 `src/`에 두었습니다.
2. **`sensors_3d.yaml`**: `src/`의 세 설정에 있는 파일은 Setup Assistant 템플릿(`/head_mount_kinect/...`)이라 `/smart/desk/points`를 구독하지 않습니다. 실제 데스크 Octomap 설정은 팀원 업로드 사본(`history/2026-08-25_...`, `history/2026-08-30_...`)에만 있습니다(`octomap_frame: map`).
3. **모션 파일**
   - `src/smart_star_moveit_config/config/motion_library/chicken.yaml` (09-05 11:05 초안)은 36행 들여쓰기 오류로 YAML 파싱에 실패합니다. 원본 그대로 두었습니다. 정상 버전은 `smart_moveit_config`의 `chicken.yaml`(13:06)이고, 노드는 그쪽을 읽습니다.
   - `hello2.yaml`은 그리퍼 4축을 포함한 19축이라, `play_motion()`의 15축 순서 검사에서 거부됩니다. `ik_solver_0831_dd.py`의 `main()`에서도 `hello2` 호출은 주석 처리되어 있습니다.
4. **`smart_moveit_config/config/initial_positions.yaml`**: 로컬 파일은 대회 후(09-27, cuMotion 작업 중) `L_arm_joint 0 → 0.150`으로 수정되어 있었습니다. 그래서 대회 당시 값(08-30 zip, 0)을 넣었습니다.
5. **스크립트**는 대회 후 추가된 cuMotion 백엔드 스위치(`motion_backend`)가 들어가기 전의 사본입니다. cuMotion 작업은 별도 저장소에 있습니다.
6. **하드코딩된 값**:
   - 노드 `main()`의 목표 좌표, 책상 박스 크기와 위치
   - 프레임 `base_link`
   - 모션 라이브러리 경로 대체값 `Path(__file__).parent / "smart_moveit_config"` (원래 `~/ros2_ws/src`에서 실행하던 구조)
   - `src/smart/config/gazebo.launch.py` 34행 주석의 `/home/dohyeon/ros2_ws/...`
   - 카메라 토픽 `/camera/camera/...`, `/smart/d435i/depth/points`
7. **빠진 것**:
   - YOLO 가중치 `yolo11n-seg.pt` (6 MB, 제외)
   - 작업영역 메시를 만든 스크립트와 점 데이터 (`find_workspace.py`, `bake_stl.py`, `valid_points*.npy` 등)는 팀원 업로드 `smart` 패키지 안에만 있고 작성자가 불분명해서 제외했습니다. 결과물 STL만 포함했습니다.
   - 시나리오 상위 로직(순찰, 가스 감지, Gemini 승인, TCP 통신)은 팀원 코드라 포함하지 않았습니다.
8. 패키지 메타데이터의 `ros-industrial` / `olmer@gmail.com`, `TODO@email.com`, URDF 머리말의 `brawner@gmail.com`은 템플릿과 SolidWorks exporter의 기본 문구입니다.
