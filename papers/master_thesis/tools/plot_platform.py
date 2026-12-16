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
    b.plot(v * 3.6, DRAG * v**2, color="#7f7f7f", ls=":", label=r"drag $c_d v^2$, $c_d = 0.5$ N s$^2$/m$^2$")
    b.set_xlabel("vehicle speed (km/h)")
    b.set_ylabel("force (N)")
    b.set_ylim(0, 850)
    b.legend(loc="center left", bbox_to_anchor=(0.0, 0.66), fontsize=8)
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
    marks = [(0, "start", "black", "o"),
             (int(np.argmax(np.abs(kappa))), "tightest corner ($R$ = 18.7 m)", "#b00020", "s"),
             (int(np.argmax(ay)), "peak demand ($R$ = 50.5 m)", "#1f5aa6", "D"),
             (int(np.argmin(np.hypot(x + 238.5, y - 631.9))), "marginal corner", "#d9822b", "^"),
             (int(np.argmin(np.hypot(x - 30, y - 840))), "bump", "#7f3c8d", "v")]
    for i, name, color, mk in marks:
        a.plot(x[i], y[i], mk, ms=6, mfc="white", mec=color, mew=1.6, label=name, zorder=3)
    a.set_ylim(y.min() - 40, y.max() + 520)
    a.legend(loc="upper center", ncol=2, fontsize=6.8, handletextpad=0.3, columnspacing=0.8, borderaxespad=0.0)
    fig.colorbar(pts, ax=a, orientation="horizontal", fraction=0.05, pad=0.02,
                 label=r"$v^2|\kappa|$ (m/s$^2$)")
    a.set_title(f"(a) Silverstone raceline, {s[-1] / 1000:.2f} km", fontsize=9)

    b.plot(s / 1000, v, color="#1f5aa6", lw=1.0)
    b.set_ylabel(r"$v_{\mathrm{rl}}$ (m/s)")
    b.set_ylim(0, 31)
    b.set_title("(b) reference speed", fontsize=9)

    c.plot(s / 1000, ay, color="#1f5aa6", lw=1.0)
    for level, text in ((0.70, r"$0.70\,g$"), (0.35, r"$0.35\,g$")):
        c.axhline(level * 9.81, color="#555555", ls=":", lw=0.9)
        c.text(1.01, level * 9.81, text, fontsize=7, color="#555555", ha="left", va="center",
               transform=c.get_yaxis_transform())
    c.set_ylabel(r"$v^2|\kappa|$ (m/s$^2$)")
    c.set_xlabel("arc length $s$ (km)")
    c.set_ylim(0, 7.8)
    c.set_title("(c) lateral demand of the raceline", fontsize=9)
    plt.setp(b.get_xticklabels(), visible=False)
    fig.savefig(OUT / "raceline.pdf")


def cog():
    """Side view of the ADS-DV geometry with the centre of gravity and the static axle loads."""
    m, l_f, l_r, h, r = 255.0, 0.738, 0.795, 0.315, 0.258
    L = l_f + l_r
    fzf, fzr = m * 9.81 * l_r / L, m * 9.81 * l_f / L
    fig, ax = plt.subplots(figsize=(6.3, 3.0), constrained_layout=True)
    ax.grid(False); ax.set_aspect("equal"); ax.axis("off")
    ax.plot([-0.75, L + 0.75], [0, 0], color="black", lw=1.0)
    body = np.array([[-0.62, 0.12], [-0.62, 0.42], [-0.1, 0.55], [0.35, 0.82], [0.75, 0.82], [0.95, 0.55],
                     [L + 0.6, 0.30], [L + 0.72, 0.16], [-0.62, 0.12]])
    ax.fill(body[:, 0], body[:, 1], color="#e8eef7", ec="#7a8aa6", lw=0.8, zorder=1)
    for xw in (0.0, L):
        ax.add_patch(plt.Circle((xw, r), r, fc="#444444", ec="black", lw=0.8, zorder=2))
        ax.add_patch(plt.Circle((xw, r), 0.09, fc="#bbbbbb", ec="black", lw=0.6, zorder=3))
    xc = l_r
    ax.add_patch(matplotlib.patches.Wedge((xc, h), 0.07, 0, 90, fc="black", zorder=4))
    ax.add_patch(matplotlib.patches.Wedge((xc, h), 0.07, 180, 270, fc="black", zorder=4))
    ax.add_patch(plt.Circle((xc, h), 0.07, fc="none", ec="black", lw=0.9, zorder=4))
    ax.text(xc + 0.10, h + 0.10, "CoG", fontsize=8)
    dim = dict(arrowstyle="<->", lw=0.8, color="#1f5aa6", shrinkA=0, shrinkB=0)
    yd = -0.22
    ax.annotate("", (0, yd), (xc, yd), arrowprops=dim)
    ax.text(xc / 2, yd - 0.09, f"$l_r$ = {l_r:.3f} m", ha="center", fontsize=7.5, color="#1f5aa6")
    ax.annotate("", (xc, yd), (L, yd), arrowprops=dim)
    ax.text(xc + l_f / 2, yd - 0.09, f"$l_f$ = {l_f:.3f} m", ha="center", fontsize=7.5, color="#1f5aa6")
    ax.annotate("", (0, yd - 0.26), (L, yd - 0.26), arrowprops=dim)
    ax.text(L / 2, yd - 0.35, f"wheelbase $L$ = {L:.3f} m", ha="center", fontsize=7.5, color="#1f5aa6")
    for xx in (0, xc, L):
        ax.plot([xx, xx], [-0.02, yd - 0.30], color="#1f5aa6", lw=0.4, ls=":")
    ax.annotate("", (xc + 0.30, 0), (xc + 0.30, h), arrowprops=dim)
    ax.plot([xc, xc + 0.36], [h, h], color="#1f5aa6", lw=0.4, ls=":")
    ax.text(xc + 0.26, h / 2, f"$h$ = {h:.3f} m", ha="right", va="center", fontsize=7.5, color="#1f5aa6",
            bbox=dict(fc="#e8eef7", ec="none", pad=0.5))
    load = dict(arrowstyle="-|>", lw=1.1, color="#b00020", mutation_scale=9)
    for xw, f, share, side in ((0.0, fzr, 100 * l_f / L, -1), (L, fzf, 100 * l_r / L, 1)):
        ax.annotate("", (xw + 0.12 * side, -0.02), (xw + 0.12 * side, -0.20), arrowprops=load)
        ax.text(xw + 0.17 * side, -0.12, f"{f:.0f} N\n({share:.1f} %)", fontsize=7, color="#b00020", va="center",
                ha="left" if side > 0 else "right")
    ax.text(L + 0.80, 0.85, "front", fontsize=7.5, ha="right", color=GREY_TXT)
    ax.text(-0.70, 0.85, "rear", fontsize=7.5, ha="left", color=GREY_TXT)
    spec = ("$m$ = 255 kg, $I_z$ = 114.1 kg m$^2$\n"
            "track 1.203 m, wheel radius 0.258 m\n"
            "static front share: 51.9 % configured,\n51.0 % measured in the simulator")
    ax.text(L + 0.95, 0.35, spec, fontsize=7, va="center", ha="left",
            bbox=dict(fc="white", ec="#999999", lw=0.6, boxstyle="round,pad=0.4"))
    ax.set_xlim(-0.8, L + 2.75); ax.set_ylim(-0.72, 0.95)
    fig.savefig(OUT / "adsdv_cog.pdf")


def qss():
    """Quasi-static speed profiles of the reference for several friction levels (Eqs. 5.13-5.14)."""
    s, x, y, _, kappa, v_rl, _ = np.genfromtxt(OUT.parents[2] / "data" / "traj_race_cl.csv",
                                               delimiter=";", comments="#").T
    ds = np.diff(np.r_[s, s[-1] + (s[-1] - s[-2])])
    m, cd = 255.0, 0.5

    def profile(a_lat, a_dec, a_acc, vmax=27.77):
        v = np.minimum(np.minimum(v_rl, vmax), np.sqrt(a_lat / np.maximum(np.abs(kappa), 1e-6)))
        n = len(v)
        def a_lon(vv, kk, amax, drive):
            e = amax * np.sqrt(max(0.0, 1 - (vv**2 * abs(kk) / a_lat) ** 2))
            return max(0.0, e - cd * vv**2 / m) if drive else e
        for _ in range(2):
            for i in range(2 * n - 1, -1, -1):
                i0, j = i % n, (i + 1) % n
                v[i0] = min(v[i0], np.sqrt(v[j]**2 + 2 * a_lon(v[j], kappa[j], a_dec, False) * ds[i0]))
            for i in range(2 * n):
                i0, j = i % n, (i - 1) % n
                v[i0] = min(v[i0], np.sqrt(v[j]**2 + 2 * a_lon(v[j], kappa[j], a_acc, True) * ds[j]))
        return v
    fig, axes = plt.subplots(2, 1, figsize=(6.3, 4.2), constrained_layout=True)
    curves = [(None, "raceline $v_{\\mathrm{rl}}$", "black", "-")]
    for mu, color in ((0.70, "#1f5aa6"), (0.52, "#d9822b"), (0.35, "#b00020")):
        ag = 0.75 * mu * 9.81
        curves.append(((0.84 * ag, min(3.71, ag), min(5.71, ag)), f"budget at $\\mu$ = {mu:.2f}", color, "-"))
    for lims, label, color, ls in curves:
        v = v_rl if lims is None else profile(*lims)
        for ax, (lo, hi) in zip(axes, ((0, s[-1]), (1350, 2150))):
            k = (s >= lo) & (s <= hi)
            ax.plot(s[k] / 1000 if ax is axes[0] else s[k], v[k], color=color, ls=ls, lw=1.0 if lims is None else 1.3,
                    label=label if ax is axes[0] else None)
    axes[0].set_xlabel("arc length $s$ (km)"); axes[0].set_ylabel("speed (m/s)")
    axes[0].set_title("(a) whole lap", fontsize=9)
    axes[0].legend(loc="lower center", ncol=4, fontsize=7, bbox_to_anchor=(0.5, -0.02))
    axes[0].set_ylim(0, 31)
    axes[1].axvline(1769, color=GREY_TXT, lw=0.7, ls=":")
    axes[1].text(1774, 29, "marginal corner apex", fontsize=7, color=GREY_TXT, va="top")
    axes[1].set_xlabel("arc length $s$ (m)"); axes[1].set_ylabel("speed (m/s)")
    axes[1].set_title("(b) the approach to the marginal corner", fontsize=9)
    axes[1].set_ylim(0, 31)
    fig.savefig(OUT / "qss_profiles.pdf")


GREY_TXT = "#555555"


if __name__ == "__main__":
    import sys as _s
    if len(_s.argv) > 1:
        for name in _s.argv[1:]:
            globals()[name]()
        raise SystemExit
    assert abs(s1(3.0) - 1.0) < 1e-12 and abs(K_Y * s1(1.5) - 14.875) < 1e-12
    powertrain()
    tire()
    raceline()
    cog()
    qss()
