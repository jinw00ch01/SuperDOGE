# 저장소 구조

[← 프로젝트 README](../../README.md) · [엔지니어링 문서 목록](README.md)

> 패키지·스크립트 단위의 전체 트리입니다. ★ 는 임무 스택의 핵심 파일입니다.

```text
a2_isaac/
├─ README.md                              # 프로젝트 개요
├─ list_to_fix.md                         # 원본 프로젝트의 작업 목록 (기록용)
│
├─ docs/
│  ├─ engineering/                        # ★ 설계 근거 · 측정 · 시험 결과 (주제별 문서)
│  │                                      # 이하: 원본 프로젝트의 설계 문서·발표 자료 (기록용)
│  ├─ STUDY_AND_PLAN.md, DEMO_COMMANDS.md
│  ├─ SETUP_ISAAC_PYPI.md, SETUP_BASHRC.md # Isaac Sim PyPI venv · bashrc 셋업
│  ├─ interfaces/                         # msg/action 규격
│  ├─ system_design/, troubleshooting/, tracks/, pm_tools/, slides/, final/, legacy/
│  └─ *.svg                               # 시스템 구조도 · 임무 흐름도
│
├─ tools/
│  ├─ isaac-pypi                          # Isaac Sim PyPI 환경으로 스크립트를 돌리는 wrapper
│  └─ hud_tunnel.sh                       # 이미 떠 있는 HUD 를 Cloudflare 터널로 내보내기
│
├─ isaac_bringup/                         # ① launch 모음
│  └─ launch/
│     ├─ mvp_multi.launch.py              # ★ 임무 스택 전체 (로버 1~N 대 + Web HUD)
│     ├─ mvp.launch.py                    # 단일 로버 (namespace 없음, 원본 구성)
│     ├─ integrated_localization.launch.py, localization.launch.py   # EKF 위치 추정 (원본)
│     └─ rqt_views.launch.py, rqt_views_multi.launch.py
│
├─ isaac_sim/                             # ② 시뮬레이터 · 자산 · 학습
│  ├─ assets/
│  │  ├─ vehicle/vehicle_v3.usd           # ★ 로버 모델 (액션 그래프 내장)
│  │  ├─ generated_terrains/terrain_NNNNN/ # 지형 (heightmap · meta · 정답 장애물 지도)
│  │  ├─ markers/, rocks/, epic_obstacles/, textures/   # 광물 · 바위 · 구조물
│  │  └─ doosan-robot2/, onrobot_rg2/, d455/, rover/    # 팔 · 원본 그리퍼 · 카메라
│  ├─ worlds/                             # terrain_NNNNN.usd
│  ├─ scripts/
│  │  ├─ run_vehicle_v3.py                # ★ 시뮬레이터 실행 (단일/멀티 --rovers)
│  │  ├─ planet_physics.py, drive_limits.py   # 화성 중력·마찰, 중력에 맞춘 구동 제한
│  │  ├─ wheel_colliders.py               # 캡슐 바퀴, link 속도 상한 해제
│  │  ├─ wide_gripper.py, contact_grasp.py    # 넓은 집게, 접촉 조건부 부착
│  │  ├─ asset_paths.py                   # 다른 PC 절대경로로 저장된 재질 경로 고치기
│  │  ├─ render_portrait.py               # HUD 초상화 찍기
│  │  ├─ check_planet_physics.py, test_grip_unit.py
│  │  ├─ mars_terrain_generator_v3.py (v4, v5), build_vehicle_v3.py, bake_m0609_home.py
│  │  └─ legacy/
│  └─ rl/                                 # 강화학습 (PPO)
│     ├─ drive_env.py, righting_env.py, balance_env.py   # 구동 조절 · 넘어짐 복구 · 비탈 균형 환경
│     ├─ ppo.py, train_drive.py, train_right.py, eval_drive.py
│     ├─ probe_traction.py, probe_slope.py                 # 접지력 · 등판 한계 측정
│     └─ checkpoints/                     # 학습한 가중치 (.pt) 와 학습 기록
│
├─ isaac_drive/                           # ③ 주행
│  ├─ isaac_drive/
│  │  ├─ coverage_node.py                 # 탐색 경로 (BCD sweep + A*)
│  │  ├─ hazard_map_node.py               # ★ 깊이 카메라로 주행 중에 위험 지도 만들기 + 막힘 감지
│  │  ├─ drive_governor_node.py, balance_node.py, self_right_node.py   # 학습한 정책을 쓰는 노드
│  │  ├─ minimap_publisher.py, odom_to_estimated_pose.py
│  │  └─ navigation/                      # hazard_map · online_map · path_planner(A*) · navigator ·
│  │                                      # bcd_planner · fog_map · *_policy (numpy 추론) 등
│  └─ policies/                           # drive_governor.npz · self_right.npz · balance.npz
│
├─ isaac_perception/                      # ④ 인지
│  ├─ isaac_perception/yolo_perception_node.py   # ★ YOLO + 깊이 → 광물 world 좌표
│  └─ models/mineral_yolo_best.pt
│
├─ isaac_supervisor/                      # ⑤ 임무 관리 + Web HUD
│  ├─ isaac_supervisor/
│  │  ├─ mission_manager_node.py          # ★ EXPLORE/APPROACH/PICK/RTB/RECOVERY/ESTOP, 운영자 명령
│  │  ├─ mission_web_node.py              # ★ Web HUD 서버 (영상 중계 · 버튼 · 접속 키 · 터널)
│  │  └─ battery_monitor_node.py
│  └─ web/                                # templates/index.html · static/{css,js,img}
│
├─ isaac_manipulation/                    # ⑥ 팔 (Doosan M0609)
│  └─ isaac_manipulation/
│     ├─ arm_executor_node.py             # ★ 집기 동작 (IK · 손목 카메라 보정 · 마찰 파지 · 취소/HOME)
│     └─ kinematics.py                    # DH 파라미터 + DLS-IK
│
├─ isaac_localization/                    # ⑦ 위치 추정 (원본의 EKF·TRN. 지금 임무 스택은 정답 odom 을 씀)
│
└─ isaac_interfaces/                      # ⑧ msg/action (MissionState, Detection, ExecuteArmTask …)
```
