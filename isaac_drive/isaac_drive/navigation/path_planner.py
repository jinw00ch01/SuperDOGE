"""8연결 A* 알고리즘 + 경로 단순화.

grid: 2D numpy array uint8 (0=free, 1=blocked)
start, goal: (i, j) 튜플
반환: 셀 인덱스의 리스트 (start → goal), 못 찾으면 None
"""
import heapq
import math


_NEIGHBORS = [(-1, -1), (-1, 0), (-1, 1),
              ( 0, -1),          ( 0, 1),
              ( 1, -1), ( 1, 0), ( 1, 1)]


# 기울기 비용 1.0 (위험 문턱 바로 아래) 인 칸을 지나는 길이는 이 배수만큼 길게 친다.
# 4 → 25° 비탈 1 m 는 평지 5 m 와 같다: 돌아가는 길이 5 배 안쪽이면 돌아간다.
SLOPE_COST_GAIN = 4.0


def astar(grid, start, goal, cost=None, cost_gain: float = SLOPE_COST_GAIN):
    """cost: grid 와 같은 모양의 0…1 값 (없으면 거리만). 칸에 들어가는 걸음의 길이에
    (1 + cost_gain × cost) 를 곱한다 — 가파른 칸을 지날 수는 있지만 비싸다."""
    rows, cols = grid.shape
    si, sj = start
    gi, gj = goal
    if not (0 <= si < rows and 0 <= sj < cols
            and 0 <= gi < rows and 0 <= gj < cols):
        return None
    if grid[si, sj] == 1 or grid[gi, gj] == 1:
        return None
    if start == goal:
        return [start]

    open_set = [(0.0, start)]
    came_from = {}
    g_score = {start: 0.0}

    while open_set:
        _, cur = heapq.heappop(open_set)
        if cur == goal:
            path = [cur]
            while cur in came_from:
                cur = came_from[cur]
                path.append(cur)
            path.reverse()
            return path

        ci, cj = cur
        for di, dj in _NEIGHBORS:
            ni, nj = ci + di, cj + dj
            if ni < 0 or ni >= rows or nj < 0 or nj >= cols:
                continue
            if grid[ni, nj] == 1:
                continue
            # 대각선 이동 시 옆 셀 통해 corner-cut 방지
            if di != 0 and dj != 0:
                if grid[ci + di, cj] == 1 or grid[ci, cj + dj] == 1:
                    continue
            step_cost = math.hypot(di, dj)
            if cost is not None:
                step_cost *= 1.0 + cost_gain * float(cost[ni, nj])
            tg = g_score[cur] + step_cost
            n = (ni, nj)
            if n not in g_score or tg < g_score[n]:
                came_from[n] = cur
                g_score[n] = tg
                h = math.hypot(ni - gi, nj - gj)
                heapq.heappush(open_set, (tg + h, n))

    return None


def astar_into_disc(grid, start, goal_mask, center, radius,
                    cost=None, cost_gain: float = SLOPE_COST_GAIN):
    """goal_mask 가 참인 칸 중 가장 싸게 닿는 칸까지의 경로 (없으면 None).

    목표가 한 점이 아니라 "원 안 아무 데나" 일 때 쓴다 (기지 도착 원). goal_mask 의 칸은
    모두 원(center=(i, j) 실수, radius 칸) 안에 있어야 한다 — 남은 거리 어림값을
    "원까지의 거리" 로 잡기 때문이다."""
    rows, cols = grid.shape
    si, sj = start
    if not (0 <= si < rows and 0 <= sj < cols) or grid[si, sj] == 1:
        return None
    ci0, cj0 = center

    def h(i, j):
        return max(0.0, math.hypot(i - ci0, j - cj0) - radius)

    open_set = [(h(si, sj), start)]
    came_from = {}
    g_score = {start: 0.0}
    done = set()
    while open_set:
        _, cur = heapq.heappop(open_set)
        if cur in done:
            continue
        done.add(cur)
        ci, cj = cur
        if goal_mask[ci, cj]:
            path = [cur]
            while cur in came_from:
                cur = came_from[cur]
                path.append(cur)
            path.reverse()
            return path
        for di, dj in _NEIGHBORS:
            ni, nj = ci + di, cj + dj
            if ni < 0 or ni >= rows or nj < 0 or nj >= cols:
                continue
            if grid[ni, nj] == 1:
                continue
            if di != 0 and dj != 0:
                if grid[ci + di, cj] == 1 or grid[ci, cj + dj] == 1:
                    continue
            step_cost = math.hypot(di, dj)
            if cost is not None:
                step_cost *= 1.0 + cost_gain * float(cost[ni, nj])
            tg = g_score[cur] + step_cost
            n = (ni, nj)
            if n not in g_score or tg < g_score[n]:
                came_from[n] = cur
                g_score[n] = tg
                heapq.heappush(open_set, (tg + h(ni, nj), n))
    return None


def _crosses(hard, a, b) -> bool:
    """a → b 직선이 hard 칸을 지나는가 (a 바로 옆 칸은 보지 않는다 — 로버가 서 있는 자리)."""
    i0, j0 = a
    i1, j1 = b
    di, dj = abs(i1 - i0), abs(j1 - j0)
    si = 1 if i0 < i1 else -1
    sj = 1 if j0 < j1 else -1
    err = di - dj
    ci, cj = i0, j0
    while True:
        if hard[ci, cj] and max(abs(ci - i0), abs(cj - j0)) > 1:
            return True
        if ci == i1 and cj == j1:
            return False
        e2 = 2 * err
        if e2 > -dj:
            err -= dj; ci += si
        if e2 < di:
            err += di; cj += sj


def plan_into_disc(grid, start, center, radius, cost=None, keep_clear=(),
                   max_start_nudge: float = 8.0, hard=None):
    """start 에서 원(center=(i, j) 실수, radius 칸) 안의 빈 칸까지 가는 경로.

    목표를 한 점으로 잡으면 그 점이 막혔을 때 "가장 가까운 빈 칸" 으로 옮기게 되는데,
    그 칸이 사방이 막힌 틈이면 길이 없다 (logs/mtF 의 rover_2). 여기서는
      1) 빈 칸을 이어진 덩어리로 나누고 (대각선은 양옆이 비어야 지나가므로 4방향 연결),
      2) 원 안에 빈 칸이 있는 덩어리만 남긴 뒤,
      3) 시작 칸이 그런 덩어리에 없으면 (로버가 부풀린 영역 안에 서 있다) 가장 가까운
         그런 칸에서 시작하고 (max_start_nudge 칸까지. hard 가 있으면 거기까지의 직선이
         hard 칸 = 부풀리기 전의 진짜 장애물을 지나지 않는 칸만 — 장애물 건너편에서
         시작하는 계획을 내면 로버가 장애물을 뚫고 간다),
      4) 그 덩어리의 원 안 칸 중 가장 싸게 닿는 곳으로 간다.
    keep_clear: [(i, j, r)] — 그 원 안은 도착 자리로 삼지 않는다 (서 있는 다른 로버 옆).
    그 때문에 도착 자리가 하나도 안 남으면 keep_clear 없이 다시 고른다.

    return (path | None, note). note: "" 또는 무슨 일이 있었는지 (로그용)."""
    import numpy as np
    from scipy import ndimage

    rows, cols = grid.shape
    free = np.asarray(grid) == 0
    lab, n = ndimage.label(free)
    if n == 0:
        return None, "빈 칸이 없음"
    ii, jj = np.mgrid[0:rows, 0:cols]
    disc = (ii - center[0]) ** 2 + (jj - center[1]) ** 2 <= radius * radius
    goal_all = disc & free
    if not goal_all.any():
        return None, "기지 둘레에 빈 칸이 없음"
    goal_pref = goal_all.copy()
    for (ki, kj, kr) in keep_clear:
        goal_pref &= (ii - ki) ** 2 + (jj - kj) ** 2 > kr * kr

    si = min(max(int(start[0]), 0), rows - 1)
    sj = min(max(int(start[1]), 0), cols - 1)
    notes = []
    for goal, tag in ((goal_pref, ""), (goal_all, "다른 로버 옆 자리까지 허용")):
        if not goal.any():
            continue
        ok = np.zeros(n + 1, dtype=bool)
        ok[np.unique(lab[goal])] = True
        ok[0] = False
        reach = ok[lab]                       # 도착 자리와 이어진 빈 칸
        s, moved = (si, sj), 0.0
        if not reach[si, sj]:
            k = int(math.ceil(max_start_nudge))
            a0, a1 = max(0, si - k), min(rows, si + k + 1)
            b0, b1 = max(0, sj - k), min(cols, sj + k + 1)
            fi, fj = np.nonzero(reach[a0:a1, b0:b1])
            if len(fi) == 0:
                notes.append("시작 칸이 도착 자리와 이어져 있지 않음")
                continue
            d2 = (fi + a0 - si) ** 2 + (fj + b0 - sj) ** 2
            s = None
            for m in np.argsort(d2, kind="stable"):
                if d2[m] > max_start_nudge ** 2:
                    break
                c = (int(fi[m] + a0), int(fj[m] + b0))
                if hard is None or not _crosses(hard, (si, sj), c):
                    s, moved = c, float(math.sqrt(d2[m]))
                    break
            if s is None:
                notes.append("시작 칸이 도착 자리와 이어져 있지 않음")
                continue
        mask = goal & (lab == lab[s])
        path = astar_into_disc(grid, s, mask, center, radius, cost=cost)
        if path:
            if moved > 0.0:
                notes.append(f"시작 칸을 {moved:.0f} 칸 옮김")
            if tag:
                notes.append(tag)
            return path, ", ".join(notes)
    return None, ", ".join(dict.fromkeys(notes)) or "길 없음"


def simplify_path(grid, path, max_skip=20, cost=None, cost_slack: float = 0.15):
    """Line-of-sight 단순화: 가능하면 멀리있는 셀로 점프.

    A* 출력은 셀 단위라 너무 빽빽함. 직선으로 막힘 없이 도달 가능한
    최대 점프 길이로 줄여서 navigator 가 따라가기 좋게 만듦.
    """
    if not path or len(path) <= 2:
        return list(path)
    simplified = [path[0]]
    i = 0
    while i < len(path) - 1:
        # path[i] 에서 직선 line-of-sight 가능한 가장 먼 점 찾기
        j_far = min(i + max_skip, len(path) - 1)
        while j_far > i + 1:
            # cost 가 있으면: 지름길이 원래 경로보다 가파른 칸을 지나면 안 된다
            # (A* 가 비탈을 돌아가게 짠 길을 직선으로 펴서 다시 비탈로 보내지 않게).
            limit = None
            if cost is not None:
                limit = max(float(cost[c]) for c in path[i:j_far + 1]) + cost_slack
            if _line_of_sight(grid, path[i], path[j_far], cost, limit):
                break
            j_far -= 1
        simplified.append(path[j_far])
        i = j_far
    return simplified


def _line_of_sight(grid, a, b, cost=None, cost_limit=None):
    """Bresenham 으로 a→b 사이에 막힌 셀 있는지."""
    i0, j0 = a
    i1, j1 = b
    di = abs(i1 - i0)
    dj = abs(j1 - j0)
    si = 1 if i0 < i1 else -1
    sj = 1 if j0 < j1 else -1
    err = di - dj
    ci, cj = i0, j0
    while True:
        if grid[ci, cj] == 1:
            return False
        if cost_limit is not None and cost[ci, cj] > cost_limit:
            return False
        if ci == i1 and cj == j1:
            return True
        e2 = 2 * err
        if e2 > -dj:
            err -= dj; ci += si
        if e2 < di:
            err += di; cj += sj
