# SOURCES

Drive 경로의 `2026_PROJECT/`는 팀 공유 폴더입니다. 시각은 KST이고, Drive 수정 시각은 UTC에 9시간을 더한 값입니다.
"local"은 domon PC의 `/home/dohyeon/ros2_ws/src/`이고, 읽기만 하고 복사했습니다.
"teammate-uploaded"는 domon이 작업한 파일을 팀원(통합 담당)이 대신 Drive에 올린 사본입니다.
코드는 원본 그대로 두었고, 바꾼 것은 아래 "선택/조합"에 적은 파일 교체뿐입니다.

## src/

| repo path | source | owner | modified | note |
|---|---|---|---|---|
| `src/smart/` | `2026_PROJECT/기타/smart.zip` (id `1IL_aJFEAA5CqWAISo7gstfyEno-mwLNi`) | domon | 2026-08-29 22:00–23:00 (zip 23:07) | 08-29 URDF 패키지 그대로. 세 MoveIt 설정의 SRDF/ros2_control/컨트롤러 조인트 이름과 모두 일치 (자동 검사) |
| `src/smart_moveit_config/` | local `smart_moveit_config/` | domon | 08-29 22:16 – 09-05 13:56 | `기타/smart_moveit_config.zip` (08-30 14:55)보다 최신. zip에는 `hello2`/`chicken`/`bad`가 없고 `hello.yaml`이 이전 버전(허리 0.10, 24 s) |
| `src/smart_moveit_config/config/initial_positions.yaml` | `2026_PROJECT/기타/smart_moveit_config.zip` (id `11ZbqdY9o0nY5mfLt4OoaJwvvCCrSPyn2`) | domon | 08-30 | **선택/조합**: local 파일이 09-27 12:57(cuMotion 작업 중)에 `L_arm_joint: 0 → 0.150`으로 수정되어 있어서 대회 당시 값으로 교체 |
| `src/smart_moveit_config/config/motion_library/bad.yaml` | local | domon | 09-05 13:56 | Google Doc `지능형로봇대회/제목 없는 문서` (id `1pPHegk7ZG6Q0wB9ubrPYMfOcttbZ3UQmJ-F1Eajyyj8`, 09-05 13:59)를 txt로 내보내 비교함. 내용이 같고 Docs가 들여쓰기 공백만 줄인 것이라 따로 넣지 않음 |
| `src/smart_star_moveit_config/` | local `smart_star_moveit_config/` | domon | 08-30 14:31 – 17:12, `chicken.yaml` 09-05 11:05 | `기타/smart_star_moveit_config.zip` (id `1fdh6tU4JIyKuLKaPP9GQAMje2l3GR0Ao`, 08-30 14:58)보다 최신. zip은 배율 0.1, 관절 한계 1.0, IK res 0.005/timeout 0.05, 400 Hz이고 `chicken.yaml`이 없음 (기본 설정 + RRT\* 중간본이라 history에 넣지 않음) |
| `src/smart_prm_moveit_config/` | local `smart_prm_moveit_config/` | domon | 08-30 14:33 – 19:53 | Drive `지능형로봇대회/smart_prm_moveit_config/` (08-30 17:21)보다 최신. local에서 `RRTConnectkConfigDefault`(dual_arm)를 추가하고 IK timeout을 0.04 → 0.06으로 바꿈. Drive 사본은 history |
| `src/smart_perception/` (아래 1개 제외) | local `smart_perception/` | domon | 08-18 – 08-22 | `yolo11n-seg.pt` (6.2 MB, 모델)와 `__pycache__` 제외 |
| `src/smart_perception/smart_perception/table_cloud_filter.py` | `2026_PROJECT/기타/smart_perception.zip` (id `1zLZH7DLz0ZqPDHpPQETbTm2u7jHCoK39`) | domon | 08-20 21:33 | **선택/조합**: local에는 `.pyc`만 남아 있었음. local `.pyc` 헤더의 원본 mtime(08-20 21:33)과 크기(12,387 B)가 zip의 `.py`와 정확히 같아서, 빌드된 것과 같은 소스로 확인됨 |

## scripts/

`local original_clients` = `/home/dohyeon/ros2_ws/src/.cumotion_runtime/original_clients/`. cuMotion 백엔드 스위치(`motion_backend`, 09-27)를 넣기 직전에 만든 원본 사본입니다. 현재 `ros2_ws/src/*.py`와 비교하면 `gpu_pipeline()`/`gpu_planner()` 호출만 다릅니다.

| repo path | source | owner | modified | note |
|---|---|---|---|---|
| `scripts/ik_solver_0831_dd.py` | local original_clients | domon | 내용 기준 09-05 (사본 생성 09-27 12:37) | Drive 08-31 21:57 업로드본보다 최신. `ros2_ws/src/__pycache__/ik_solver_0831_dd.cpython-312.pyc` 헤더에 09-05 11:01 원본(57,361 B)이 기록되어 있고, 최종본(57,849 B)은 `play_motion("bad")`(bad.yaml 09-05 13:56)를 호출. 변경점: `turn_rpy()`, MoveIt 실패 상세 로그, `arm_trajectory_client`, CIRC 현재 TCP 시작, attention 값, 계획 시간 8 s |
| `scripts/ik_solver_prm.py` | local original_clients | domon | 08-31 21:38 | Drive `지능형로봇대회/ik_solver_prm.py` (id `1aVOb3gPVY7ZWg7nxqLxvP9YAzdFzAG0v`)와 바이트 단위로 같음 |
| `scripts/ik_solver.py` | local original_clients | domon | 08-29 23:05 이후 (정확한 날짜 미상) | RRT\*, MarkerGenerator, ObstacleManager. Drive `기타/ik_solver.py` (08-29, RRTConnect, 마커 없음)는 history |
| `scripts/ik_solver_node.py` | local original_clients | domon | 미상 (09-27 이전) | 기본 RRTConnect 버전 |
| `scripts/angle_solver.py` | local original_clients | domon | 2026-06-01 | 06-01자 ros2_ws 백업본과 같음 |
| `scripts/attention_mov.py` | local original_clients | domon | 08-02 이후 | Drive `MECA/attention_mov.py` (08-02)보다 최신: attention 자세의 어깨2/손목1 75° → 100°, 팔꿈치 0° → −30°, 부동소수 오차 처리(`FLOAT_EPSILON`) |
| `scripts/table_octomap.py` | `2026_PROJECT/기타/table_octomap.py` (id `1j-i26KdfHabFSZmOPawFcxR8ol49CZUP`) | domon | 08-20 21:44 | YOLO 책상 마스크 버전. `src/smart_perception/.../table_octomap.py` (08-22, 전달만 하는 버전)와 다른 파일 |

## workspace/

| repo path | source | owner | modified | note |
|---|---|---|---|---|
| `workspace/workspace_left_safe.stl` | `2026_PROJECT/지능형로봇대회/backup/smart/workspace_left_safe.stl` (id `15gvyxL_nwWdExTjU1MfBE6-O1_6EKHCD`) | domon | 08-30 15:41 | domon이 팀원 backup 폴더에 업로드 |
| `workspace/workspace_right_safe.stl` | `.../backup/smart/workspace_right_safe.stl` (id `1v6cJhyqgawBkCHplsB_EA0IffVt-xb5y`) | domon | 08-30 15:41 | 위와 같음 |

## history/

| repo path | source | owner | modified | note |
|---|---|---|---|---|
| `history/2026-08-02_meshes_drive-misc/` | `2026_PROJECT/기타/spine_link.STL`, `R_wrist_link3.STL` | domon | 08-02 | 이 저장소의 어떤 URDF도 참조하지 않음. 다른 곳에서 같은 파일을 찾지 못함 (MECA 시기 메시와 크기가 같음) |
| `history/2026-08-24_smart_urdf_teammate-uploaded/smart.urdf` | `2026_PROJECT/기타/smart.urdf` (id `1QixqKBh-MSlh1EOxIaPMYeVFr2eSuRIv`) | teammate-uploaded | 08-24 19:07 | 가동 20축 (바퀴 fixed), `D435i_optical_joint` 있음. 08-29와 다름 |
| `history/2026-08-25_smart_moveit_config_teammate-uploaded/` | `2026_PROJECT/지능형로봇대회/backup/smart_moveit_config/` | teammate-uploaded | 08-18 – 08-25 | `.DS_Store`, `._*`, `__pycache__` 제외. 데스크 `PointCloudOctomapUpdater` `sensors_3d.yaml`, `gazebo_moveit.launch.py`, Pilz planning yaml, 배율 2.0, IK timeout 0.15 |
| `history/2026-08-29_ik_solver/ik_solver.py` | `2026_PROJECT/기타/ik_solver.py` (id `1S8XdwL7u7TUBfg9anpPH1aUI_mQVo4Uv`) | domon | 08-29 23:07 | RRTConnect, 마커/장애물 없음 (`ik_solver_node.py`와 거의 같음) |
| `history/2026-08-30_smart_prm_moveit_config_drive/` | `2026_PROJECT/지능형로봇대회/smart_prm_moveit_config/` (id `1DcKQzMDLNohdvs1wLQ_PSliKxUwq9eWb`) | domon | 08-30 14:33 – 17:21 | local보다 이전 (RRTConnect 없음, IK timeout 0.04) |
| `history/2026-08-30_smart_star_moveit_config_teammate-uploaded/` | `2026_PROJECT/지능형로봇대회/0830/smart_star_moveit_config/` | teammate-uploaded | 08-22 – 08-30 15:50 | local과 다름: `demo.launch.py`에 `smart`의 `publish_workspace_mesh` 노드 추가, 데스크 `sensors_3d.yaml`, 60 Hz, IK timeout 0.05, rviz 설정 |
| `history/2026-08-31_ik_solver_0831_dd_drive/ik_solver_0831_dd.py` | `2026_PROJECT/지능형로봇대회/ik_solver_0831_dd.py` (id `1UE0NHDCWmBgjSA-NJzPf67A_WSBABf5B`) | domon | 08-31 21:57 | 08-31 Drive 업로드본 |
| `history/2026-08-31_smart_base/` | 개인 Drive `smart_base.zip` (id `1BDCYBYqVZ1sbfG_FKaGzJHkHpI64CXUe`) | domon | 08-31 14:30 | SolidWorks → URDF 출력, 회전 15축이 모두 continuous (+ prismatic 5축), 메시 경로 `package://smart_base/meshes/`. `export.log` 제외 (Windows 사용자 경로에 실명 포함). `meshes/base_link.STL`은 `기타/base_link.STL` (08-31)과 같은 파일 |
| `history/2026-09-02_smart_urdf_final/urdf/smart.urdf` | `2026_PROJECT/지능형로봇대회/smart (1).urdf` (id `179WEEmm5QhoT-hhjcA52tn5ruLSr00dB`) | domon | 09-03 01:03 (UTC 09-02) | 대회 최종 URDF. 루트 `nav_base_link`, 바퀴 fixed, 왼팔 손목3/그리퍼 변경 |
| `history/2026-09-02_smart_urdf_final/meshes/visual/L_*.STL` | `2026_PROJECT/지능형로봇대회/L_{end_link,gripper_link1,gripper_link2,wrist_link3}.STL` | domon | 09-03 00:38 | 위 URDF용 왼팔 메시 4개. 나머지 메시는 `src/smart/meshes/visual/` 사용 |
| `history/2026-09-02_smart_urdf_teammate-uploaded/smart.urdf` | `2026_PROJECT/지능형로봇대회/smart.urdf` (id `1-t4nLSZh6UG8KmlN8mDfzQnt-v_mmHK_`) | teammate-uploaded | 09-02 03:28 | 최종본과 같고 왼팔 손목3/그리퍼만 이전 형상 |

## 확인했지만 넣지 않은 것

| 대상 | 이유 |
|---|---|
| `지능형로봇대회/ik_solver_0831.py` (팀원, 08-31 21:48, 52,851 B) | `ik_solver_0831_dd.py`와 약 98% 같은 팀원 사본. 팀원 코드라 제외 |
| `ik_solver_lib.py` (`0830/`, `backup/`), `robot_control_node.py`, `backup/patrol_manager.py`, FABGUARD, `custom_nav2`, `robot_ws`, `dongulee`, `moving_platform` | 팀원 코드 (라이브러리화, 통합, Nav2) |
| `backup/realsense-ros`, `slam_toolbox`, `sllidar_ros2` | 외부 오픈소스 |
| `지능형로봇대회/0830/smart/`, `backup/smart/` (팀원 업로드 `smart` 패키지) | URDF는 위 사본과 겹침. 작업영역 생성 스크립트(`find_workspace.py`, `bake_stl.py`, `interactive_baker.py`, `make_workspace.sh`, `publish_workspace_mesh.py`, `RIGHT.py`)와 `valid_points*.npy`(최대 9 MB)는 작성자를 확인할 수 없어 제외 |
| `catch_pipe/`, `real_pipe_base/`, `pipe_base.zip` | 다른 팀원 소유의 소품 URDF |
| `지능로봇_SMART_개발계획서_08_24_.hwp` | 보고서 문서 (개인정보 포함) |
| `기타/moveit_controllers.yaml`, `기타/ros2_controllers.yaml` (08-20, domon) | `src/smart_moveit_config/config/`의 같은 이름 파일과 md5가 같음 |
| `기타/base_link.STL` (08-31, domon) | `history/2026-08-31_smart_base/smart_base/meshes/base_link.STL`과 같음 |
| local `ros2_ws/src/smart/` (10-29), `smart_fes_*`, `smart_festival_*`, `smart_robo_*` | 대회 이후 (공학페스티벌) |
| local `motion_backend.py`, `.cumotion_runtime/`, 개인 Drive `smart_cumotion/` | 대회 이후 cuMotion 작업, 별도 저장소 |
| `smart_perception/.../yolo11n-seg.pt` | 모델 가중치 (6.2 MB) |
