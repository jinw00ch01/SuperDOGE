# 시작하기

[← 프로젝트 README](../../README.md) · [엔지니어링 문서 목록](README.md)

> 실행 환경, 빌드, 기본 구성(로버 2 대)과 표준 시험 구성(로버 3 대)을 띄우는 명령입니다.

## 요구 사항

| 항목 | 버전 |
|---|---|
| OS | Ubuntu 24.04 |
| ROS 2 | Jazzy (`/opt/ros/jazzy`) |
| 시뮬레이터 | Isaac Sim 5.1 — PyPI 배포판을 Python 3.11 가상환경에 설치 |
| GPU | NVIDIA RTX 계열 (개발·시험은 VRAM 8 GB 노트북 1 대에서 했습니다) |

- Isaac Sim 은 `tools/isaac-pypi` 래퍼로 실행합니다. 시스템 ROS(Python 3.12)와 Isaac Sim(Python 3.11)의 환경을 섞지 않게 해 줍니다.
- 설치 절차는 아래 "Isaac Sim 설치" 에 있습니다.

## Isaac Sim 설치

Isaac Sim 은 시스템 Python 과 분리된 Python 3.11 가상환경에 한 번 설치합니다. Ubuntu 24.04 의 기본 Python 은 3.12 라서 3.11 은 `uv` 로 받습니다.

```bash
uv venv --python 3.11 --seed ~/dev_ws/isaac_sim_pypi/venv
source ~/dev_ws/isaac_sim_pypi/venv/bin/activate
pip install "isaacsim[all,extscache]==5.1.0" --extra-index-url https://pypi.nvidia.com
python -c "import isaacsim; print('OK', isaacsim.__file__)"     # 설치 확인
deactivate
```

- 내려받는 양이 수 GB 입니다. 처음 실행할 때 NVIDIA 라이선스 동의를 묻습니다.
- 다른 경로에 설치했다면 `export ISAAC_PYPI_VENV=/경로/venv` 로 알려 줍니다 (`tools/isaac-pypi` 가 읽습니다).
- 임무 스택(ROS 2 패키지)은 이 가상환경에 설치하지 않습니다. 시뮬레이터와 임무 스택은 ROS 2 토픽으로만 이어집니다.

## 빌드

```bash
source /opt/ros/jazzy/setup.bash
cd ~/dev_ws/rover_ws
colcon build --symlink-install
```

Python 가상환경을 켠 셸에서는 빌드가 실패합니다. `/opt/ros/jazzy/setup.bash` 만 source 한 셸에서 빌드하세요.

## 실행 (터미널 3 개)

> 기본 구성: 로버 2 대 · `terrain_00026` · 로버당 광물 2 개 채집 → 기지 복귀 → MISSION_COMPLETE.
> launch 기본값이 이 구성이라 인자를 생략해도 됩니다. 옵션은 [엔지니어링 문서](README.md)의 각 문서에 있습니다
> (시뮬레이터: `--physics` `--grasp` `--gripper` `--wheel-collider` `--link-speed-cap` `--flip-at` …,
> launch: `map_source` `self_right` `drive_governor` `hud_public` `hud_key` `hud_actions` …).

### 터미널 1 — Isaac Sim
```bash
cd ~/dev_ws/rover_ws/src/a2_isaac
tools/isaac-pypi isaac_sim/scripts/run_vehicle_v3.py \
    --terrain terrain_00026 --rovers rover_1 rover_2
```
로버 3 대 구성은 아래 "로버 3 대 (표준 시험 구성)" 의 명령을 쓰세요.
콘솔에 다음이 나오면 T2:
```
[run_v3] ready — 2대 vehicle namespaces: /rover_1, /rover_2
```
로버 1 대만, 화면 없이 가볍게: `--rovers rover_1 --no-viewport --render-every 2`.

### 터미널 2 — 임무 스택 (+ Web HUD)
```bash
source /opt/ros/jazzy/setup.bash
source ~/dev_ws/rover_ws/install/setup.bash
cd ~/dev_ws/rover_ws
ros2 launch isaac_bringup mvp_multi.launch.py          # rovers:="rover_1 rover_2" collection_goal:=2
```
빌드는 `/opt/ros/jazzy/setup.bash` 만 source 한 셸에서 `colcon build --symlink-install` (Python venv 를 켠 셸에서는 실패합니다).

### 터미널 3 — 브라우저
```bash
xdg-open http://localhost:8088
```
위쪽 `rover_1` / `rover_2` 탭으로 상태·카메라를 바꿉니다. 다른 기기나 인터넷 주소로 여는 방법은 [Web HUD](web-hud.md) 문서에 있습니다.

**종료**: T2 에서 `Ctrl+C` → 임무 스택과 Web HUD 가 내려갑니다.

## 로버 3 대 (표준 시험 구성)

이 저장소의 회귀 시험에 쓰는 구성입니다 (terrain_00015, 로버당 광물 6 개). 설계와 결과는 [로버 3 대 운용](multi-rover.md) 문서에 있습니다.

```bash
# 터미널 1 — 시뮬레이터 (로버 3 대, 화면 없이)
tools/isaac-pypi isaac_sim/scripts/run_vehicle_v3.py --terrain terrain_00015 \
    --rovers rover_1 rover_2 rover_3 --no-viewport --render-every 2
# 터미널 2 — 임무 스택
ros2 launch isaac_bringup mvp_multi.launch.py rovers:=rover_1,rover_2,rover_3 \
    terrain_id:=terrain_00015 collection_goal:=6 self_right:=true
```

## 옵션을 찾을 곳

| 무엇을 바꾸나 | 문서 |
|---|---|
| 중력·마찰·바퀴 형상 (`--physics`, `--wheel-collider`, `--wheel-grip`, `--link-speed-cap`) | [물리 모델과 접지력](physics-and-traction.md) |
| 파지 방식·집게 (`--grasp`, `--gripper`) | [광물 파지](grasping.md) |
| 지도 작성 방식·지형 스캐너 (`map_source`, `--terrain-scanner`, `terrain_scan`) | [지도 작성과 주행](mapping-and-navigation.md) |
| 전복 방지·복구 (`tilt_guard`, `self_right`, `--flip-at`) | [기울기 반사](tilt-guard.md), [강화학습 실험](reinforcement-learning.md) |
| 실행 속도 (`--render-preset`, `--render-every`, `--worker-threads`, `--cpu-pin`, `--profile-trace`) | [시뮬레이션 성능](performance.md) |
| 원격 접속·운영자 버튼 (`hud_public`, `hud_key`, `hud_actions`) | [Web HUD](web-hud.md) |
