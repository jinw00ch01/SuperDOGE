# tools/

ROS 2 패키지가 아닌 실행 도구입니다 (colcon build 대상 아님).

## isaac-pypi

Isaac Sim 5.1 (PyPI 배포판) 환경으로 Python 스크립트를 실행하는 wrapper 입니다.

```bash
tools/isaac-pypi <python-script> [args...]
tools/isaac-pypi isaac_sim/scripts/run_vehicle_v3.py --terrain terrain_00026 --rovers rover_1 rover_2
```

- Ubuntu 24.04 · Jazzy 에서는 시스템 ROS(Python 3.12)의 환경 변수를 걷어내고 Isaac Sim 에 내장된 Jazzy 라이브러리만 씁니다. Isaac Sim 은 Python 3.11 이라 둘을 섞으면 `rclpy` import 가 깨집니다.
- 설치 절차는 [시작하기](../docs/engineering/getting-started.md) 문서에 있습니다.

| 환경 변수 | 기본값 | 의미 |
|---|---|---|
| `ISAAC_PYPI_VENV` | `~/dev_ws/isaac_sim_pypi/venv` | Isaac Sim 을 설치한 가상환경 |
| `ISAAC_ROS_DISTRO` | 설치된 시스템 ROS 를 따름 | `jazzy` 또는 `humble` 강제 |
| `RMW_IMPLEMENTATION` | `rmw_fastrtps_cpp` | RMW 구현체 |

## hud_tunnel.sh

Web HUD 의 인터넷 주소를 확인하거나 닫습니다. 주소는 임무 스택을 `hud_public:=true` 로 띄울 때 HUD 가 엽니다. 자세한 내용은 [Web HUD](../docs/engineering/web-hud.md) 문서에 있습니다.

```bash
tools/hud_tunnel.sh         # 지금 열려 있는 주소
tools/hud_tunnel.sh stop    # 닫기
```

## record_rovers.py

로버마다 추적 카메라 영상을 처음부터 `MISSION_COMPLETE` 까지 mp4 로 저장합니다 (로버 하나에 파일 하나).

```bash
source ~/dev_ws/rover_ws/env.sh && source ~/dev_ws/rover_ws/install/setup.bash
python3 tools/record_rovers.py ~/videos/run1     # 스택을 띄우기 전이나 직후에 실행
#   → ~/videos/run1/rover_1.mp4, rover_2.mp4, rover_3.mp4
```

- 영상 서버(`hud_video_node`, 127.0.0.1:8090)에서 추적 카메라 MJPEG 를 받아 ffmpeg 로 넘깁니다. 인코더는 GPU 의 NVENC(`h264_nvenc`), 없으면 `libx264` 입니다.
- 시간축은 시뮬레이션 시각(odom 의 stamp)입니다. 시뮬레이터가 실시간보다 느려도 영상은 실제 속도로 재생됩니다 (기본 20 fps, `--fps`).
- 왼쪽 위에 로버 이름 · 임무 단계 · 수집 수 · 경과 시각을 얹습니다. 그 로버가 `MISSION_COMPLETE` 가 되고 3 초(`--tail`) 뒤 그 파일을 닫습니다.
- 녹화하는 동안은 세 로버의 추적 카메라를 모두 그리므로 시뮬레이터가 녹화하지 않을 때보다 느립니다.
- `--stop-sim 100` 을 주면 `MISSION_COMPLETE` 를 기다리지 않고 시뮬레이션 100 초에 멈춥니다 (짧은 장면만 찍을 때).

## record_hud.py

Web HUD 화면을 처음부터 `MISSION_COMPLETE` 까지 mp4 로 녹화합니다 (이 PC 에서, 창을 띄우지 않고).

```bash
source ~/dev_ws/rover_ws/env.sh && source ~/dev_ws/rover_ws/install/setup.bash
PYTHONPATH=~/dev_ws/rover_ws/venv/lib/python3.12/site-packages:$PYTHONPATH \
    python3 tools/record_hud.py ~/videos/rover_1_HUD.mp4 --rover rover_1   # 스택을 띄우기 전에 실행
```

- 화면 없는 Chrome(임시 프로필)이 `http://localhost:8088/?rover=<로버>` 를 1920×1080 으로 열고, DevTools 화면 전송으로 받은 장을 ffmpeg(NVENC)로 넘깁니다. HUD 가 아직 없으면 뜰 때까지 기다립니다.
- 시간축은 시뮬레이션 시각이라 실제 속도로 재생됩니다 (`--timebase wall` 이면 보이던 그대로). 시뮬레이션이 시작되기 전은 담지 않습니다.
- 고른 로버가 `MISSION_COMPLETE` 가 되고 3 초 뒤 멈춥니다 (`--until all` 이면 모든 로버). `--stop-sim <초>` 를 주면 그 시뮬레이션 시각에 멈춥니다.
- 화면 위쪽에 HUD 의 접속 주소(같은 네트워크 · 인터넷)가 보입니다 — 접속 키는 보이지 않습니다.

다른 컴퓨터의 브라우저에서 녹화하려면 HUD 왼쪽 위 **● REC** 를 누르고 그 탭을 공유합니다 ([Web HUD](../docs/engineering/web-hud.md)).
