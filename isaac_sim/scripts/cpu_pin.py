"""성능 코어(P)·효율 코어(E)가 섞인 CPU 에서 스레드를 어디에 둘지 정한다.

왜 필요한가
-----------
시뮬레이션 속도는 시뮬레이터 주 스레드 하나가 정한다. 노트북이 뜨거워져 CPU 전력이
20 W 로 묶이면 (2026-11-29 실측: 표면 온도 센서가 55 °C 를 넘으면 thermald 가 65 → 20 W)
P 코어와 E 코어의 클럭이 2.7 GHz 로 같아지고, 스케줄러가 주 스레드를 절반 넘게 E 코어에
올린다. 같은 클럭이면 P 코어가 한 번에 더 많은 일을 하므로 주 스레드는 P 코어에 두는 편이
빠르다 (주 스레드 CPU 시간 15.9 → 14.3 s / 600 step).

  · 시뮬레이터 주 스레드 → P 코어
  · ROS 노드 (mvp_multi.launch.py 의 cpu_pin) → E 코어 (P 코어를 비워 둔다)
  · 시뮬레이터의 다른 스레드(렌더·작업 스레드)는 건드리지 않는다

P/E 구분이 없는 CPU 에서는 아무것도 하지 않는다. root 권한은 필요 없다.
"""
from __future__ import annotations

import os


def _cpu_list(path: str) -> set:
    try:
        text = open(path).read().strip()
    except OSError:
        return set()
    out = set()
    for part in text.split(","):
        if part:
            a, _, b = part.partition("-")
            out.update(range(int(a), int(b or a) + 1))
    return out


def hybrid_cores() -> tuple[set, set]:
    """(P 코어 번호들, E 코어 번호들). 구분이 없는 CPU 면 둘 다 빈 집합."""
    p = _cpu_list("/sys/devices/cpu_core/cpus")
    e = _cpu_list("/sys/devices/cpu_atom/cpus")
    if not p or not e:
        return set(), set()
    return p, e


def pin_main_thread() -> str:
    """이 프로세스의 주 스레드만 P 코어에 묶는다. 한 일을 설명하는 문장을 돌려준다."""
    p, _e = hybrid_cores()
    if not p:
        return "P/E 코어 구분이 없는 CPU — 그대로 둠"
    try:
        os.sched_setaffinity(os.getpid(), p)
    except OSError as exc:
        return f"실패 ({exc})"
    return f"주 스레드를 P 코어 {sorted(p)} 에 둠"

