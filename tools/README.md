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
