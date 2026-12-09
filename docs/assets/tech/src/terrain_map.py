# terrain_NNNNN 의 heightmap.npy 와 meta.json 으로 지형 지도를 그린다 (영어 라벨).
import json, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
from matplotlib.lines import Line2D

tdir, out = sys.argv[1], sys.argv[2]
h = np.load(f"{tdir}/heightmap.npy")
obs = np.load(f"{tdir}/obstacle_grid.npy")
m = json.load(open(f"{tdir}/meta.json"))
ox, oy = m["origin"]["x"], m["origin"]["y"]
sx, sy = m["size_m"]
ext = [ox, ox + sx, oy, oy + sy]
fig, axes = plt.subplots(1, 2, figsize=(13.6, 6.4), dpi=150)
ax = axes[0]
im = ax.imshow(h, origin="lower", extent=ext, cmap="terrain")
cb = fig.colorbar(im, ax=ax, fraction=0.046, pad=0.03); cb.set_label("height (m)")
b = m["basecamp"]
ax.add_patch(Circle((b["center"]["x"], b["center"]["y"]), b["radius"], fill=False, ec="#111", lw=2))
for e in m["epic_obstacles"]:
    w, d = e["footprint_m"]
    ax.add_patch(Rectangle((e["position"]["x"] - w / 2, e["position"]["y"] - d / 2), w, d, fc="#5b4636", ec="#111", alpha=0.85))
col = {"blue_mineral": "#22b8e6", "yellow_mineral": "#ffd400", "green_gas": "#22c55e"}
for mi in m["minerals"]:
    ax.plot(mi["position"]["x"], mi["position"]["y"], "o", ms=8, mfc=col[mi["type"]], mec="#111", mew=1.2)
for s in m["spawn_locations"]:
    ax.plot(s["x"], s["y"], "^", ms=7, mfc="white", mec="#111", mew=1.2)
handles = [Line2D([], [], marker="o", ls="", ms=8, mfc=c, mec="#111", label=k) for k, c in col.items()]
handles += [Line2D([], [], marker="^", ls="", ms=7, mfc="white", mec="#111", label="start candidate"),
            Line2D([], [], marker="s", ls="", ms=9, mfc="#5b4636", mec="#111", label="structure"),
            Line2D([], [], marker="o", ls="", ms=11, mfc="none", mec="#111", mew=2, label="base")]
ax.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, -0.09), ncol=3, frameon=False, fontsize=9)
ax.set_title("heightmap.npy + meta.json"); ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
ax2 = axes[1]
ax2.imshow(obs, origin="lower", extent=ext, cmap="gray_r", vmin=0, vmax=1)
ax2.add_patch(Circle((b["center"]["x"], b["center"]["y"]), b["radius"], fill=False, ec="#d00", lw=1.5))
ax2.set_title("obstacle_grid.npy (black = blocked)"); ax2.set_xlabel("x (m)")
fig.suptitle(f'{m["terrain_id"]} · seed {m["seed"]}', fontsize=12)
fig.tight_layout()
fig.savefig(out, facecolor="white", bbox_inches="tight", pad_inches=0.25)
print(h.shape, obs.shape, obs.dtype, obs.mean())
