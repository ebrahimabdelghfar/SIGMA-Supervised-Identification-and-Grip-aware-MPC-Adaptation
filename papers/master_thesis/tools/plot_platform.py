"""Draws the Chapter 3 platform figures: the ADS-DV powertrain and the PhysX lateral tire curve.

Values come from Carla_ASU_Bridge/config/carla_interface_config.yaml (torque curve, final
drive, wheel radius) and from the bridge's live feedback/vehicle_physics (k_y = 17, k_x = 2).
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

OUT = Path(__file__).resolve().parents[1] / "Figures"
plt.rcParams.update({"font.family": "serif", "mathtext.fontset": "cm", "font.size": 9,
                     "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "grid.alpha": 0.25, "legend.frameon": False})

TORQUE = np.array([[0.0, 55.7], [2915.0, 55.7], [3500.0, 46.4], [4000.0, 40.6]])
FINAL_DRIVE, R_WHEEL, DRAG = 3.5, 0.258, 0.5      # -, m, N/(m/s)^2 (MPC drag_coeff)
K_Y, K_X = 17.0, 2.0


def s1(k):
    """PhysX tire smoothing function, saturating at K = 3."""
    k = np.minimum(k, 3.0)
    return k - k**2 / 3.0 + k**3 / 27.0


def powertrain():
    rpm = np.linspace(0, 4000, 400)
    tq = np.interp(rpm, TORQUE[:, 0], TORQUE[:, 1])
    power_kw = tq * rpm * 2 * np.pi / 60 / 1000
    v = rpm * 2 * np.pi / 60 / FINAL_DRIVE * R_WHEEL
    fx = tq * FINAL_DRIVE / R_WHEEL

    fig, (a, b) = plt.subplots(1, 2, figsize=(6.0, 2.4), constrained_layout=True)
    a.plot(rpm, tq, color="#1f5aa6", label="torque")
    a.set_xlabel("motor speed (rpm)")
    a.set_ylabel("torque (N m)", color="#1f5aa6")
    a.set_ylim(0, 65)
    a2 = a.twinx()
    a2.plot(rpm, power_kw, color="#c0392b", ls="--", label="power")
    a2.set_ylabel("power (kW)", color="#c0392b")
    a2.set_ylim(0, 20)
    a2.grid(False)
    a2.spines["right"].set_visible(True)
    a.set_title("(a) motor map", fontsize=9)

    b.plot(v * 3.6, fx, color="#1f5aa6", label="tractive force at the wheels")
    b.plot(v * 3.6, DRAG * v**2, color="#7f7f7f", ls=":", label=r"drag $0.5\,v^2$")
    b.set_xlabel("vehicle speed (km/h)")
    b.set_ylabel("force (N)")
    b.set_ylim(0, 850)
    b.legend(loc="lower left", fontsize=8)
    b.set_title("(b) single-speed drive, 3.5:1", fontsize=9)
    fig.savefig(OUT / "powertrain.pdf")


def tire():
    alpha = np.radians(np.linspace(0, 14, 400))
    fig, ax = plt.subplots(figsize=(4.2, 2.6), constrained_layout=True)
    c_norm = K_Y * s1(3.0 / K_X)             # C_lat / F_z at the rest load
    for mu, shade in ((0.70, "#1f5aa6"), (0.525, "#5b8fd1"), (0.35, "#9dbbe6")):
        fy = mu * s1(c_norm * np.tan(alpha) / mu)
        ax.plot(np.degrees(alpha), fy, color=shade, label=rf"$\mu={mu:g}$")
        a_pk = np.degrees(np.arctan(3 * mu / c_norm))
        ax.plot(a_pk, mu, "o", color=shade, ms=3)
    ax.plot(np.degrees(alpha), c_norm * alpha, color="#7f7f7f", ls=":", lw=0.8,
            label=r"initial slope $14.875\,F_z$")
    ax.set_xlabel(r"slip angle $\alpha$ (deg)")
    ax.set_ylabel(r"$F_y/F_z$")
    ax.set_ylim(0, 0.85)
    ax.legend(loc="lower right", fontsize=8)
    fig.savefig(OUT / "physx_tire.pdf")


def raceline():
    s, x, y, _, kappa, v, _ = np.genfromtxt(OUT.parents[2] / "data" / "traj_race_cl.csv",
                                           delimiter=";", comments="#").T
    ay = v**2 * np.abs(kappa)
    fig = plt.figure(figsize=(6.3, 4.6), constrained_layout=True)
    grid = fig.add_gridspec(2, 2, width_ratios=[1.0, 1.35])
    a = fig.add_subplot(grid[:, 0])
    b = fig.add_subplot(grid[0, 1])
    c = fig.add_subplot(grid[1, 1], sharex=b)

    a.grid(False)
    pts = a.scatter(x, y, c=ay, s=2, cmap="viridis", vmin=0, vmax=5)
    a.set_aspect("equal")
    a.set_xticks([]); a.set_yticks([])
    for side in a.spines.values():
        side.set_visible(False)
    marks = [(0, "start", "black", (14, -4)), (int(np.argmax(ay)), "tightest corner", "#b00020", (-62, -26)),
             (int(np.argmin(np.hypot(x + 245, y - 615))), "marginal corner", "#d9822b", (-66, 16)),
             (int(np.argmin(np.hypot(x + 5, y - 837))), "bump", "#7f3c8d", (6, 12))]
    for i, name, color, offset in marks:
        a.plot(x[i], y[i], "o", ms=5, mfc="none", mec=color, mew=1.4)
        a.annotate(name, (x[i], y[i]), xytext=offset, textcoords="offset points", fontsize=7, color=color,
                   arrowprops=dict(arrowstyle="-", color=color, lw=0.6))
    fig.colorbar(pts, ax=a, orientation="horizontal", fraction=0.05, pad=0.02,
                 label=r"$v^2|\kappa|$ (m/s$^2$)")
    a.set_title(f"(a) Silverstone raceline, {s[-1] / 1000:.2f} km", fontsize=9)

    b.plot(s / 1000, v, color="#1f5aa6", lw=1.0)
    b.set_ylabel(r"$v_{\mathrm{rl}}$ (m/s)")
    b.set_ylim(0, 31)
    b.set_title("(b) reference speed", fontsize=9)

    c.plot(s / 1000, ay, color="#1f5aa6", lw=1.0)
    for level, text in ((0.70, r"$0.70\,g$, initial surface"), (0.35, r"$0.35\,g$, final surface")):
        c.axhline(level * 9.81, color="#555555", ls=":", lw=0.9)
        c.text(0.05, level * 9.81 + 0.12, text, fontsize=7, color="#555555", ha="left", va="bottom",
               bbox=dict(facecolor="white", edgecolor="none", pad=0.6, alpha=0.85))
    c.set_ylabel(r"$v^2|\kappa|$ (m/s$^2$)")
    c.set_xlabel("arc length $s$ (km)")
    c.set_ylim(0, 7.8)
    c.set_title("(c) lateral demand of the raceline", fontsize=9)
    plt.setp(b.get_xticklabels(), visible=False)
    fig.savefig(OUT / "raceline.pdf")


if __name__ == "__main__":
    assert abs(s1(3.0) - 1.0) < 1e-12 and abs(K_Y * s1(1.5) - 14.875) < 1e-12
    powertrain()
    tire()
    raceline()
