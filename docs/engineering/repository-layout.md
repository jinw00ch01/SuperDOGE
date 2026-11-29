# 저장소 구조

[← 프로젝트 README](../../README.md) · [엔지니어링 문서 목록](README.md)

> 패키지·스크립트 단위의 전체 트리입니다. ★ 는 임무 스택의 핵심 파일입니다.

```text
a2_isaac/
├─ README.md                              # 프로젝트 개요
│
├─ docs/engineering/                      # ★ 설계 근거 · 측정 · 시험 결과 (주제별 문서)
│  └─ terrain_meta_schema.json            # 지형 meta.json 의 JSON Schema
│
├─ tools/
│  ├─ isaac-pypi                          # Isaac Sim PyPI 환경으로 스크립트를 돌리는 wrapper
│  └─ hud_tunnel.sh                       # HUD 인터넷 주소 확인 · 닫기
│
├─ isaac_bringup/                         # ① launch 모음
│  └─ launch/
│     ├─ mvp_multi.launch.py              # ★ 임무 스택 전체 (로버 1~N 대 + Web HUD)
│     └─ mvp.launch.py                    # 단일 로버 (namespace 없음, 원본 구성)
│
├─ isaac_sim/                             # ② 시뮬레이터 · 자산 · 학습
│  ├─ assets/
│  │  ├─ vehicle/vehicle_v3.usd           # ★ 로버 모델 (액션 그래프 내장)
│  │  ├─ generated_terrains/terrain_NNNNN/ # 지형 (heightmap · meta · 정답 장애물 지도)
│  │  ├─ markers/                         # 광물 3 종 (tier2_mineral/), 베이스캠프 건물
│  │  ├─ Western_Stylised_Rock/, epic_obstacles/, textures/   # 바위 · 구조물 · 지형 무늬
│  │  └─ d455/materials/, rover/SubUSDs/  # 로버 모델이 참조하는 재질 · 무늬
│  ├─ worlds/                             # terrain_NNNNN.usd
│  ├─ scripts/
│  │  ├─ run_vehicle_v3.py                # ★ 시뮬레이터 실행 (단일/멀티 --rovers)
│  │  ├─ planet_physics.py, drive_limits.py   # 화성 중력·마찰, 중력에 맞춘 구동 제한
│  │  ├─ wheel_colliders.py               # 캡슐 바퀴, link 속도 상한 해제
│  │  ├─ wide_gripper.py, contact_grasp.py    # 넓은 집게, 접촉 조건부 부착
│  │  ├─ asset_paths.py                   # 다른 PC 절대경로로 저장된 재질 경로 고치기
│  │  ├─ render_portrait.py               # HUD 초상화 찍기
│  │  ├─ camera_gate.py, cpu_pin.py       # 안 보는 카메라 끄기, CPU 코어 배정
│  │  ├─ spawn_spread.py, extra_minerals.py, terrain_scanner.py   # 출발 자리 · 광물 추가 · 지형 스캐너
│  │  └─ check_planet_physics.py          # 중력 · 마찰 측정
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
└─ isaac_interfaces/                      # ⑦ msg/action (MissionState, Detection, ExecuteArmTask …)
```

## 원본에서 가져오지 않은 것

원본 저장소에 있던 것 가운데 이 프로젝트를 띄우는 데 쓰이지 않는 것은 지웠습니다. 필요하면 원본 저장소나 이 저장소의 git 기록(커밋 `f180bc0` 까지)에서 볼 수 있습니다.

| 지운 것 | 이유 |
|---|---|
| `isaac_localization/` 와 그 launch · rviz 설정 | EKF · 지형 대조 위치 추정. 이 프로젝트의 임무 스택은 정답 odom 을 쓰고 이 패키지를 쓰지 않습니다 |
| 지형 생성기 (`mars_terrain_generator_v3\~v5.py`), 로버 모델 빌드 스크립트 (`build_vehicle_v3.py` 외), 이전 단계 로버 모델 | 결과물(`worlds/`, `generated_terrains/`, `vehicle_v3.usd`)만 씁니다 |
| `isaac_manipulation/scripts/`, `isaac_perception/scripts/` | 팔 단독 데모와 YOLO 데이터 수집·학습 스크립트. 학습된 모델 파일만 씁니다 |
| `rqt_views*.launch.py`, `run_vehicle_v4_test.py`, `test_grip_unit.py`, `isaac_sim/scripts/legacy/` | 원본의 디버그 · 실험용 |
| 원본의 설계 · 일정 · 발표 문서, 패키지별 README | 팀 프로젝트 진행 기록 |
| 실행 중에 열리지 않는 자산 115 개 (96 MB): `doosan-robot2/` (팔의 URDF · USD 원본), `onrobot_rg2/` (원본 그리퍼의 URDF · mesh), `rover/Mars_Rover.usd`, `d455/rsd455.usd`, `rocks/`, `markers/` 의 이전 광물 모델, `worlds/mars_exploration_world.usd` | 로버 모델(`vehicle_v3.usd`)을 만들 때 쓴 재료이거나 이전 단계의 것입니다. 지형 30 개 · 로버 모델 · 광물 3 종에서 참조를 따라가 닿지 않는 파일만 지웠습니다 (커밋 `2f9810e` 까지 기록에 있음) |

`d455/materials/` 와 `rover/SubUSDs/` 는 이름과 달리 지금도 쓰입니다 — `vehicle_v3.usd` 가 그 안의 재질 파일을 참조합니다.
