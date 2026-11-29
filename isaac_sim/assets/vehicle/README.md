# 로버 모델

| 파일 | 설명 |
|---|---|
| `vehicle_v3.usd` | 6 륜 로버 + Doosan M0609 팔 + 카메라. 센서 발행·주행·팔 제어·정답 odom 의 액션 그래프가 파일 안에 들어 있어, 지형에 reference 하고 play 하면 ROS 2 토픽이 살아납니다. 다른 USD 를 reference 하지 않는 자립 파일입니다. |

- 원본 프로젝트에서 만든 파일을 그대로 씁니다. 집게·바퀴 충돌 형상·물리 값은 파일을 고치지 않고 실행할 때 덧입힙니다 (`isaac_sim/scripts/wide_gripper.py`, `wheel_colliders.py`, `planet_physics.py`).
- 차체 재질(MDL)은 `../rover/SubUSDs/materials/` 를 저장 당시의 절대 경로로 가리킵니다. 그 디렉터리를 옮기면 재질을 못 찾습니다. checkout 위치가 다른 경우는 `isaac_sim/scripts/asset_paths.py` 가 실행 시 경로를 고칩니다.
- 쓰는 곳: `isaac_sim/scripts/run_vehicle_v3.py` (임무 시뮬레이션), `isaac_sim/rl/drive_env.py` (강화학습 환경), `isaac_sim/scripts/render_portrait.py`.
