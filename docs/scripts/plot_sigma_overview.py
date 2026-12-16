#!/usr/bin/env python3
"""Draws the SIGMA overview figure for the README in a light and a dark variant.

The tire curves are read from the identified-vs-nominal CSV of the decaying-friction
comparison, so the panel shows what the stack identified in that run.
"""
import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrowPatch, FancyBboxPatch

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
CSV = os.path.join(ROOT, "graphs/cmp_ours_vs_baseline_decay_mu/pacejka_identified_vs_nominal_by_scenario.csv")
PHOTO = os.path.join(ROOT, "docs/images/carla_silverstone.jpg")
OUT = os.path.join(ROOT, "docs/images")
OURS = "SIGMA-decay-mu"
TRUTH = next(row[0] for row in csv.reader(open(CSV)) if row[0].startswith("Ground truth"))
W, H = 170, 69  # canvas in data units, 10 per inch

THEMES = {
    "light": dict(bg="white", fg="#1F2328", sub="#59636E", line="#1F2328", panel="#F6F8FA", edge="#D0D7DE",
                  sim="#DDF4FF", ident="#E8E3FF", sup="#FFF1D6", mpc="#DAFBE1", node="white",
                  ours="#0969DA", truth="#BF3989", grid="#D0D7DE"),
    "dark": dict(bg="#0D1117", fg="#E6EDF3", sub="#9198A1", line="#C9D1D9", panel="#161B22", edge="#3D444D",
                 sim="#0C2D48", ident="#2A2350", sup="#3B2A0E", mpc="#0F3320", node="#0D1117",
                 ours="#58A6FF", truth="#F778BA", grid="#3D444D"),
}


def load_curves():
    curves = {}
    for row in csv.reader(open(CSV)):
        if row[0] in (OURS, TRUTH) and row[1] in ("front", "rear"):
            curves.setdefault((row[0], row[1]), ([], []))
            curves[(row[0], row[1])][0].append(float(row[2]))
            curves[(row[0], row[1])][1].append(float(row[3]) / 1000.0)
    # The CSV repeats the plant curve once per run; keep one copy, ordered by slip angle.
    for key, (alpha, force) in curves.items():
        pairs = sorted(dict(zip(alpha, force)).items())
        curves[key] = ([p[0] for p in pairs], [p[1] for p in pairs])
    return curves


def box(ax, x, y, w, h, fill, t, title=None, radius=1.2, lw=1.0):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle=f"round,pad=0,rounding_size={radius}",
                                fc=fill, ec=t["edge"], lw=lw, zorder=1))
    if title:
        ax.text(x + w / 2, y + h - 1.6, title, ha="center", va="center", fontsize=12.5,
                fontweight="bold", color=t["fg"], zorder=3)


def node(ax, x, y, w, h, text, t, size=10.5, fill=None):
    ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h, boxstyle="round,pad=0,rounding_size=0.8",
                                fc=fill or t["node"], ec=t["edge"], lw=0.9, zorder=2))
    ax.text(x, y, text, ha="center", va="center", fontsize=size, color=t["fg"], zorder=3, linespacing=1.5)


def arrow(ax, p, q, t, style="-|>", ls="-", rad=0.0, lw=1.3):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle=style, mutation_scale=13, lw=lw, ls=ls, color=t["line"],
                                 connectionstyle=f"arc3,rad={rad}", zorder=4, shrinkA=0, shrinkB=0))


def route(ax, pts, t, ls="-", lw=1.3):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=t["line"], lw=lw, ls=ls, zorder=4, solid_joinstyle="miter")


def elbow(ax, pts, t, ls="-", lw=1.3):
    """Draws a right-angled route through `pts` with an arrowhead on its last segment."""
    route(ax, pts, t, ls, lw)
    arrow(ax, pts[-2], pts[-1], t, ls=ls, lw=lw)


def neural_net(ax, cx, cy, t):
    layers = [4, 6, 6, 2]
    xs = [cx - 4.5, cx - 1.5, cx + 1.5, cx + 4.5]
    pts = [[(x, cy + (i - (n - 1) / 2) * 1.35) for i in range(n)] for x, n in zip(xs, layers)]
    for a, b in zip(pts, pts[1:]):
        for p in a:
            for q in b:
                ax.plot([p[0], q[0]], [p[1], q[1]], color=t["sub"], lw=0.35, alpha=0.6, zorder=2)
    for layer in pts:
        for p in layer:
            ax.add_patch(Circle(p, 0.42, fc=t["node"], ec=t["fg"], lw=0.8, zorder=3))
    for p, s in zip(pts[0], [r"$\delta$", r"$\omega$", r"$v_y$", r"$v_x$"]):
        ax.text(p[0] - 0.9, p[1], s, ha="right", va="center", fontsize=10, color=t["fg"])
    for p, s in zip(pts[-1], [r"$e_{\omega}$", r"$e_{v_y}$"]):
        ax.text(p[0] + 0.8, p[1], s, ha="left", va="center", fontsize=10, color=t["fg"])


def tire_axes(fig, rect, curves, axle, t, legend):
    ax = fig.add_axes(rect)
    ax.set_facecolor(t["node"])
    for side in ax.spines.values():
        side.set_color(t["edge"])
    a, f = curves[(TRUTH, axle)]
    ax.plot(a, f, color=t["truth"], lw=1.6, ls="--", label="Ground truth")
    a, f = curves[(OURS, axle)]
    ax.plot(a, f, color=t["ours"], lw=2.0, label="Identified")
    ax.set_title(f"{axle.capitalize()} axle", fontsize=10, color=t["fg"], pad=3)
    ax.set_xlabel(r"slip angle $\alpha$ [rad]", fontsize=8.5, color=t["sub"], labelpad=1)
    ax.set_ylabel(r"$F_y$ [kN]", fontsize=8.5, color=t["sub"], labelpad=1)
    ax.tick_params(labelsize=7.5, colors=t["sub"], length=2)
    ax.grid(color=t["grid"], lw=0.5)
    if legend:
        ax.legend(fontsize=7.5, loc="lower right", frameon=False, labelcolor=t["fg"])


def draw(theme):
    t = THEMES[theme]
    curves = load_curves()
    fig = plt.figure(figsize=(W / 10, H / 10), facecolor=t["bg"])
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, W)
    ax.set_ylim(0, H)
    ax.axis("off")

    # Simulation
    box(ax, 1, 10, 37, 58, t["sim"], t, "Full-Scale Simulation")
    img = plt.imread(PHOTO)
    ax.imshow(img, extent=(3, 36, 41, 61), zorder=2, aspect="auto")
    ax.text(19.5, 38, "Formula Student car, Silverstone (CARLA)", ha="center", fontsize=9.5, color=t["sub"])
    node(ax, 19.5, 29, 26, 7, "Data\n" + r"$[\,v_x,\ v_y,\ \omega,\ \delta,\ a\,]$", t)
    node(ax, 19.5, 19.5, 26, 4.2, r"Friction schedule $\mu(t)$: 0.70 $\to$ 0.35", t, size=9.5)

    # Identification
    box(ax, 42, 32, 53, 36, t["ident"], t, "On-Track Tire Identification")
    node(ax, 51, 57, 15, 7, "Nominal model\n" + r"$f_{model}(\mathbf{x},\mathbf{u},\mathbf{\Phi_p})$", t, size=10)
    neural_net(ax, 69, 52, t)
    ax.text(69, 60.6, "S4D residual network", ha="center", fontsize=10, color=t["fg"])
    node(ax, 85.5, 57, 14, 7, "Corrected model\n" + r"$f_{model}+f_{NN}$", t, size=10)
    node(ax, 53, 43, 18, 6.2, "Fiala brush fit\n" + r"$\hat\mu,\ \sigma_\mu$  (1 Hz)", t, size=10)
    node(ax, 85.5, 43, 17, 6.2, "Pacejka fit per axle\n" + r"$\mathbf{\Phi_p}=[B,\,C,\,D,\,E]_{f,r}$", t, size=10)
    arrow(ax, (58.5, 57), (63.6, 57), t)
    arrow(ax, (74.6, 57), (78.5, 57), t)
    arrow(ax, (85.5, 53.5), (85.5, 46.1), t)
    elbow(ax, [(85.5, 60.5), (85.5, 63.6), (51, 63.6), (51, 60.6)], t, ls="--", lw=1.1)
    ax.text(68, 64.2, r"model update with $\mathbf{\Phi_p}$, about every 2 min", ha="center", fontsize=8.5, color=t["sub"])

    # Tire curves from the decaying-friction run
    tire_axes(fig, [44.5 / W, 13 / H, 20 / W, 14.5 / H], curves, "front", t, legend=True)
    tire_axes(fig, [71 / W, 13 / H, 20 / W, 14.5 / H], curves, "rear", t, legend=False)
    ax.text(68, 7.2, "Identified tire curves against CARLA ground truth, decaying-friction run", ha="center",
            fontsize=9, color=t["sub"])

    # Supervisor
    box(ax, 98, 10, 30, 58, t["sup"], t, "Supervisory Manager")
    node(ax, 113, 57, 22, 6, "Pure Pursuit\n(bootstrap and fall-back)", t)
    node(ax, 113, 43, 25, 8, "Arming gates\n" + r"6 safety checks + $\mathbf{\Phi_p}$ ack", t, size=10)
    node(ax, 113, 31.5, 25, 6.5, "Speed-ramp hand-over\n" + r"$\Delta t_{switch}$", t, size=10)
    node(ax, 113, 19, 22, 6, "LTV-MPC\n(active)", t)
    arrow(ax, (113, 54), (113, 47.1), t)
    arrow(ax, (113, 39), (113, 34.8), t)
    arrow(ax, (113, 28.2), (113, 22.1), t)
    # The fallback passes under the two solid routes that cross it at y = 36.9 and y = 43
    route(ax, [(124, 19), (127, 19), (127, 36.1)], t, ls="--", lw=1.1)
    route(ax, [(127, 37.7), (127, 42.2)], t, ls="--", lw=1.1)
    elbow(ax, [(127, 43.8), (127, 57), (124.1, 57)], t, ls="--", lw=1.1)
    ax.text(113, 63.2, "dashed: fallback on a failed health check", ha="center", fontsize=8.5, color=t["sub"])

    # Grip-aware MPC
    box(ax, 132, 10, 37, 58, t["mpc"], t, "Grip-Aware LTV-MPC")
    node(ax, 150.5, 54.5, 33, 13,
         "Grip ceiling from identified $D$, capped by $\hat\mu$\n" +
         r"$a_P=\dfrac{D_f F_{z,f}+D_r F_{z,r}}{m}$", t, size=10)
    node(ax, 150.5, 36.9, 33, 12,
         "Utilisation, tightening, binding axle\n" +
         r"$u=\mathrm{clip}\!\left(u_s\left(1-k_\sigma\,\sigma_\mu/\hat\mu\right)\right)$" + "\n" +
         r"$a_{\mathrm{lat}}=\min(a_{\mathrm{lat}}^{\max},\ \chi\, u\, a_c)$", t, size=10)
    node(ax, 150.5, 24.5, 33, 9,
         "Reference re-cut\n" + r"$v_{\mathrm{ref}}(s)\leq\sqrt{a_{\mathrm{lat}}\,/\,|\kappa(s)|}$", t, size=10)
    node(ax, 150.5, 14.5, 33, 6,
         r"QP: $\mathbf{x}_{k+1}=A_k\mathbf{x}_k+B_k\mathbf{u}_k$, Pacejka tires", t, size=9.5)
    arrow(ax, (150.5, 48), (150.5, 43.0), t)
    arrow(ax, (150.5, 30.9), (150.5, 29.1), t)
    arrow(ax, (150.5, 20), (150.5, 17.6), t)

    # Data flow between blocks
    elbow(ax, [(32.5, 29), (40, 29), (40, 57), (43.6, 57)], t)
    arrow(ax, (40, 43), (44, 43), t)
    arrow(ax, (94, 43), (100.5, 43), t)
    ax.text(97.3, 44.3, r"$\mathbf{\Phi_p}$", ha="center", fontsize=11, color=t["fg"])
    route(ax, [(53, 39.9), (53, 36.9), (112.2, 36.9)], t)
    arrow(ax, (113.8, 36.9), (134, 36.9), t)
    ax.text(130, 37.5, r"$\hat\mu,\ \sigma_\mu$", ha="center", va="bottom", fontsize=10, color=t["fg"])
    elbow(ax, [(125.5, 43), (130, 43), (130, 54.5), (134, 54.5)], t)
    ax.text(132, 55.2, r"$\mathbf{\Phi_p}$", ha="center", va="bottom", fontsize=11, color=t["fg"])

    # The manager is the sole writer of the command back to the vehicle
    elbow(ax, [(113, 16), (113, 3), (19.5, 3), (19.5, 10.2)], t)
    ax.text(66, 1.3, r"/drive: steering $\delta$ and speed $v$ (manager is the sole writer)", ha="center",
            fontsize=9.5, color=t["sub"])

    path = os.path.join(OUT, f"sigma_overview_{theme}.png")
    fig.savefig(path, dpi=150, facecolor=t["bg"])
    if theme == "light":
        fig.savefig(path.replace(".png", ".pdf"), facecolor=t["bg"])
    plt.close(fig)
    print(path)


if __name__ == "__main__":
    for name in THEMES:
        draw(name)
