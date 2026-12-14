"""Draws the ADS-DV dimension figure from the renders and geometry saved by capture_vehicle_views.py.

Points are projected with a pinhole model of each camera (CARLA axes: x forward, y right, z up).
Output: Figures/adsdv_dimensions.pdf.
"""
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

FIG = Path(__file__).resolve().parents[1] / "Figures"
D = json.loads((FIG / "adsdv_dimensions.json").read_text())
W, H = D["image"]
plt.rcParams.update({"font.family": "serif", "mathtext.fontset": "cm", "font.size": 9})
INK = "#b00020"


def project(view, p):
    """Projects a vehicle-frame point (m) into pixel coordinates of the named view."""
    v = D["views"][view]
    f = W / (2 * math.tan(math.radians(v["fov"]) / 2))
    d = np.subtract(p, v["loc"])
    if view == "side":       # camera on the left side, looking along +y
        depth, right, up = d[1], -d[0], d[2]
    elif view == "front":    # camera ahead, looking along -x
        depth, right, up = -d[0], -d[1], d[2]
    else:                    # camera above, looking down, car front at the top
        depth, right, up = -d[2], d[1], d[0]
    return W / 2 + f * right / depth, H / 2 - f * up / depth


def dim(ax, a, b, text, offset=(0, 0), text_offset=(0, -18)):
    a = np.add(a, offset); b = np.add(b, offset)
    ax.annotate("", a, b, arrowprops=dict(arrowstyle="<->", color=INK, lw=1.2, shrinkA=0, shrinkB=0))
    mid = (a + b) / 2
    ax.text(mid[0] + text_offset[0], mid[1] + text_offset[1], text, color=INK, ha="center", va="center",
            fontsize=8, bbox=dict(facecolor="white", edgecolor="none", alpha=0.8, pad=1.2))


def main():
    wl = D["wheels_vehicle_frame_m"]
    c, e = np.array(D["bbox_center_m"]), np.array(D["bbox_extent_m"])
    fig, axes = plt.subplots(1, 3, figsize=(6.4, 2.6), constrained_layout=True,
                             gridspec_kw={"width_ratios": [1.6, 1.0, 1.0]})
    # (left, right, top, bottom) as fractions of the image
    crops = {"side": (0.12, 0.85, 0.30, 0.84), "front": (0.24, 0.76, 0.28, 0.93), "top": (0.27, 0.73, 0.0, 1.0)}
    for ax, view in zip(axes, ("side", "front", "top")):
        img = plt.imread(FIG / f"adsdv_{view}.png")
        ax.imshow(img)
        x0, x1, y0, y1 = crops[view]
        ax.set_xlim(W * x0, W * x1); ax.set_ylim(H * y1, H * y0)
        ax.axis("off")
    ground = lambda p: [p[0], p[1], 0.0]          # the vehicle frame's origin is on the ground
    # side: wheelbase between the left-hand wheel centres below the car, length above it
    fl, rl = project("side", ground(wl[0])), project("side", ground(wl[2]))
    dim(axes[0], fl, rl, f"wheelbase {D['wheelbase_m']:.3f} m", offset=(0, 40), text_offset=(0, 34))
    top = 2 * e[2]
    nose, tail = project("side", [c[0] + e[0], c[1] - e[1], top]), project("side", [c[0] - e[0], c[1] - e[1], top])
    dim(axes[0], nose, tail, f"length {D['length_m']:.2f} m", offset=(0, -40), text_offset=(0, -34))
    # front: track between the front wheel centres, below the car
    fl, fr = project("front", ground(wl[0])), project("front", ground(wl[1]))
    dim(axes[1], fl, fr, f"track {D['track_front_m']:.3f} m", offset=(0, 40), text_offset=(0, 34))
    # top: overall width across the body
    lw, rw = project("top", [c[0], c[1] - e[1], 0]), project("top", [c[0], c[1] + e[1], 0])
    dim(axes[2], lw, rw, f"width {D['width_m']:.2f} m", offset=(0, 0), text_offset=(0, -34))
    axes[0].set_title("(a) side", fontsize=9); axes[1].set_title("(b) front", fontsize=9)
    axes[2].set_title("(c) top", fontsize=9)
    fig.savefig(FIG / "adsdv_dimensions.pdf", dpi=300)


if __name__ == "__main__":
    main()
