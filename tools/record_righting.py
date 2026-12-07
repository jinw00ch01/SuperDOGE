"""넘어짐 복구 정책을 로버 여러 대로 한 화면에 찍는다 (README 의 영상용).

    tools/isaac-pypi tools/record_righting.py --out ~/videos/righting_trained.mp4
    tools/isaac-pypi tools/record_righting.py --out ~/videos/righting_untrained.mp4 --policy untrained

학습 환경(isaac_sim/rl/righting_env.py)을 그대로 쓴다. 다른 점은 세 가지다.
  · 로버를 평평한 곳에 격자로 놓는다 (학습 때는 지형 전체에 흩어 놓는다).
  · PhysX → USD 갱신을 켜고 고정 카메라로 그린다 (학습 때는 물리만 돈다).
  · 일어선 로버는 평가(train_right.py --eval)와 같은 방식으로 팔을 접는다.
같은 --seed 면 떨어뜨리는 자세가 같아서, 학습 전·후를 같은 출발 상태로 비교할 수 있다.
--policy untrained 는 가중치를 막 초기화한 신경망이다 (행동은 표준편차 0.4 로 뽑는다).
"""
import argparse
import math
import os
import subprocess
import sys

_p = argparse.ArgumentParser()
_p.add_argument("--out", required=True, help="저장할 mp4")
_p.add_argument("--policy", default="isaac_sim/rl/checkpoints/self_right.pt",
                help="model.pt 경로, 또는 untrained")
_p.add_argument("--terrain", default="terrain_00026")
_p.add_argument("--grid", default="3x3", help="열x행")
_p.add_argument("--spacing", type=float, default=3.2, help="로버 사이 간격 (m)")
_p.add_argument("--seconds", type=float, default=16.0)
_p.add_argument("--seed", type=int, default=7)
_p.add_argument("--arm-effort", default="150,150,100,40,40,40")
_p.add_argument("--size", default="1280x720")
_p.add_argument("--fps", type=int, default=30, choices=[15, 30, 60])
_p.add_argument("--cam", default="-0.95,-0.62,0.62",
                help="격자 중심에서 카메라 쪽 방향 (x,y,z) — 거리는 격자 크기로 정한다")
_p.add_argument("--cam-dist", type=float, default=0.0, help="0 이면 격자 크기에서 계산")
args, _ = _p.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})

import carb  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from pxr import Gf, UsdGeom, UsdLux  # noqa: E402
from scipy import ndimage  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "isaac_sim", "rl"))
import drive_env  # noqa: E402
from ppo import ActorCritic  # noqa: E402
from righting_env import ACT_DIM, OBS_DIM, RightingEnv, rp  # noqa: E402
from asset_paths import localized_copy  # noqa: E402  (drive_env 가 scripts 경로를 잡아 둔다)

# 로버 모델의 재질 경로는 저장한 PC 의 절대경로라, 그대로 읽으면 로버가 빨갛게 나온다.
# 학습에는 상관없지만 영상에는 보이므로, 임무 시뮬레이터처럼 경로를 고친 복사본을 쓴다.
_add_reference = drive_env.add_reference_to_stage
_vehicle_copy = {}


def _add_reference_localized(usd_path, prim_path, **kw):
    if os.path.basename(usd_path) == "vehicle_v3.usd":
        if not _vehicle_copy:
            _vehicle_copy["path"], fixed = localized_copy(usd_path)
            print(f"[record] 로버 모델 재질 경로 {fixed} 개 고침", flush=True)
        usd_path = _vehicle_copy["path"]
    return _add_reference(usd_path=usd_path, prim_path=prim_path, **kw)


drive_env.add_reference_to_stage = _add_reference_localized

COLS, ROWS = (int(v) for v in args.grid.lower().split("x"))
W, H = (int(v) for v in args.size.lower().split("x"))


class GridRightingEnv(RightingEnv):
    """출발 자리만 격자로 바꾼 학습 환경."""

    def _grid(self) -> np.ndarray:
        if getattr(self, "_grid_xyz", None) is not None:
            return self._grid_xyz
        ok = np.zeros(self.hm.shape, dtype=bool)
        ok[self._start_cells[:, 0], self._start_cells[:, 1]] = True
        # 로버가 놓일 칸이 모두 "출발 가능" (완만하고 장애물에서 2.5 m 이상) 인 중심만 남긴다.
        whole = np.ones_like(ok)
        for r in range(ROWS):
            for c in range(COLS):
                di = int(round((r - (ROWS - 1) / 2) * args.spacing / self.res))
                dj = int(round((c - (COLS - 1) / 2) * args.spacing / self.res))
                whole &= np.roll(ok, (-di, -dj), axis=(0, 1))
        edge = int(max(COLS, ROWS) * args.spacing / self.res)
        whole[:edge] = whole[-edge:] = False
        whole[:, :edge] = whole[:, -edge:] = False
        size = (int(((ROWS - 1) * args.spacing + 3.0) / self.res),
                int(((COLS - 1) * args.spacing + 3.0) / self.res))
        rough = ndimage.maximum_filter(self.hm, size=size) - ndimage.minimum_filter(self.hm, size=size)
        if not whole.any():
            raise RuntimeError("격자를 놓을 평평한 자리가 없음 — --spacing 이나 --grid 를 줄일 것")
        rough = np.where(whole, rough, np.inf)
        ci, cj = np.unravel_index(np.argmin(rough), rough.shape)
        cx = (cj + 0.5) * self.res - self.map_w / 2
        cy = (ci + 0.5) * self.res - self.map_h / 2
        pts = []
        for r in range(ROWS):
            for c in range(COLS):
                x = cx + (c - (COLS - 1) / 2) * args.spacing
                y = cy + (r - (ROWS - 1) / 2) * args.spacing
                i, j = self._cell(x, y)
                pts.append((x, y, float(self.hm[i, j])))
        self._grid_xyz = np.array(pts)
        self.grid_center = np.array([cx, cy, float(self.hm[ci, cj])])
        print(f"[record] 격자 중심 ({cx:.1f}, {cy:.1f}), 높이 차 {rough[ci, cj]:.2f} m", flush=True)
        return self._grid_xyz

    def _sample_starts(self, k: int) -> np.ndarray:
        g = self._grid()[:k]
        base = super()._sample_starts(k)        # 높이 보정값과 yaw 는 부모 것을 쓴다
        z_off = base[:, 2] - self.hm[tuple(self._cell(base[:, 0], base[:, 1]))]
        return np.stack([g[:, 0], g[:, 1], g[:, 2] + z_off, base[:, 3]], axis=1)


torch.manual_seed(args.seed)
effort = [float(v) for v in args.arm_effort.split(",")] if args.arm_effort else None
env = GridRightingEnv(app, arm_effort=effort, terrain=args.terrain,
                      num_envs=COLS * ROWS, seed=args.seed)
model = ActorCritic(OBS_DIM, ACT_DIM)
trained = args.policy != "untrained"
if trained:
    path = args.policy if os.path.isabs(args.policy) else os.path.join(REPO, args.policy)
    model.load_state_dict(torch.load(path))

# 그리려면 물리 결과가 USD 에 쓰여야 한다 (학습 환경은 속도를 위해 꺼 둔다).
carb.settings.get_settings().set_bool("/physics/updateToUsd", True)

stage = env.stage
lights = [str(p.GetPath()) for p in stage.Traverse()
          if p.IsA(UsdLux.DistantLight) or p.IsA(UsdLux.DomeLight) or p.IsA(UsdLux.SphereLight)]
print(f"[record] 장면의 조명: {lights}", flush=True)
if not lights:
    sun = UsdLux.DistantLight.Define(stage, "/World/RecSun")
    sun.CreateIntensityAttr(2500.0)
    sun.CreateAngleAttr(1.0)
    UsdGeom.XformCommonAPI(sun.GetPrim()).SetRotate(Gf.Vec3f(55.0, 0.0, 35.0))
    dome = UsdLux.DomeLight.Define(stage, "/World/RecSky")
    dome.CreateIntensityAttr(350.0)
    dome.CreateColorAttr(Gf.Vec3f(0.95, 0.80, 0.68))

center = env.grid_center
direction = np.array([float(v) for v in args.cam.split(",")])
direction /= np.linalg.norm(direction)
dist = args.cam_dist or (max(COLS, ROWS) - 1) * args.spacing * 1.25 + 7.0
eye = center + direction * dist
target = center + np.array([0.0, 0.0, 0.4])
cam = UsdGeom.Camera.Define(stage, "/World/RecCam")
cam.GetFocalLengthAttr().Set(24.0)
cam.GetHorizontalApertureAttr().Set(20.955)
cam.GetVerticalApertureAttr().Set(20.955 * H / W)
cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.1, 500.0))
view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
UsdGeom.Xformable(cam.GetPrim()).AddTransformOp().Set(view.GetInverse())
product = rep.create.render_product("/World/RecCam", (W, H))
rgb = rep.AnnotatorRegistry.get_annotator("rgb")
rgb.attach([product])

os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
ff = subprocess.Popen(
    ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgba",
     "-s", f"{W}x{H}", "-r", str(args.fps), "-i", "-", "-c:v", "libx264", "-preset", "medium",
     "-crf", "17", "-pix_fmt", "yuv420p", "-movflags", "+faststart", args.out],
    stdin=subprocess.PIPE)

every = max(1, int(round(env.PHYSICS_HZ / args.fps)))
count = {"physics": 0, "frames": 0, "on": False}
_step = env.world.step


def step_and_capture(render=False, **kw):
    """물리 스텝마다 불린다. fps 에 맞춰 몇 스텝에 한 번 그려서 ffmpeg 로 넘긴다."""
    _step(render=False, **kw)
    count["physics"] += 1
    if not count["on"] or count["physics"] % every:
        return
    env.world.render()
    frame = rgb.get_data()
    if frame is None or getattr(frame, "size", 0) == 0:
        return
    ff.stdin.write(np.ascontiguousarray(frame, dtype=np.uint8).tobytes())
    count["frames"] += 1


env.world.step = step_and_capture
obs = env.reset_all()
for _ in range(20):                      # 렌더러가 첫 장을 내놓을 때까지
    env.world.render()
count["on"] = True

n = env.n
RET = int(4.0 / env.dt)
retract = np.zeros(n, dtype=np.int64)    # >0: 일어선 뒤 팔 접는 중
stood_at = np.full(n, np.nan)
done = np.zeros(n, dtype=bool)
for k in range(int(args.seconds / env.dt)):
    act, _, _ = model.act(obs, deterministic=trained)
    hold = (retract > 0) | done
    if hold.any():
        step = np.clip(rp.ARM_HOME - env.arm_target[hold], -0.04, 0.04)
        env.arm_target[hold] += step
        act[hold] = 0.0
    obs, _, success, truncated, info = env.step(act)
    for i in np.nonzero(retract > 0)[0]:
        retract[i] -= 1
        if retract[i] == 0:
            done[i] = True
    for i in np.nonzero(success & ~hold)[0]:
        retract[i] = RET
        stood_at[i] = info["steps"][i] * env.dt
        env.hold[i] = 0
    env.steps[:] = np.minimum(env.steps, env.max_steps - 2)   # 시간 초과로 끝내지 않는다

ff.stdin.close()
ff.wait(timeout=300)
tilt = info["tilt"]
ok = ~np.isnan(stood_at)
print(f"[record] {'학습한 정책' if trained else '학습 전'}: {n} 대 중 {int(ok.sum())} 대 일어섬"
      + (f", 걸린 시간 {np.round(np.sort(stood_at[ok]), 1).tolist()} s" if ok.any() else "")
      + f", 끝났을 때 기울기 {np.round(tilt, 0).tolist()}°", flush=True)
print(f"[record] {args.out}: {count['frames']} 장 = {count['frames'] / args.fps:.1f} 초", flush=True)
app.close()
