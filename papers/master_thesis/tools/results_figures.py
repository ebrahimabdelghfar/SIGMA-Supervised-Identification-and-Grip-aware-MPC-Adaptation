"""Draws the Chapter 7 figures from the per-run outputs under graphs/, in the thesis style.

Every time axis is simulated (plant) time, twice the logged wall clock (Section 6.2.1).
Run: python3 results_figures.py   (bag-based figures need ROS 2 sourced)
"""
import csv
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
G = ROOT / "graphs"
OUT = Path(__file__).resolve().parents[1] / "Figures"
DATA = Path(__file__).resolve().parents[1] / "data"
sys.path.insert(0, str(ROOT / "src/benchmark_runner"))
import grip_budget_log  # noqa: E402

plt.rcParams.update({"font.family": "serif", "mathtext.fontset": "cm", "font.size": 9,
                     "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "grid.alpha": 0.25, "legend.frameon": False,
                     "legend.fontsize": 8, "pdf.fonttype": 42})
BLUE, ORANGE, GREEN, GREY, RED, PURPLE = "#1f5aa6", "#d9822b", "#2e8b57", "#555555", "#b00020", "#7f3c8d"
ROAD, CLOCK, KAPPA_MC = 0.70, 2.0, 0.0246
BUMP, CORNER = (30.0, 840.0), (-238.5, 631.9)


def rows(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def controller(run):
    c = rows(G / f"control/{run}/raw/controller.csv")
    col = lambda k: np.array([float(r[k]) if r[k] else np.nan for r in c])
    d = {k: col(k) for k in ("t_run_s", "e_y_m", "v_x_mps", "steering_cmd_rad", "pos_x_m", "pos_y_m", "lap_idx")}
    d["t"] = CLOCK * d["t_run_s"]
    d["state"] = np.array([r["state"] for r in c])
    return d


def plant_mu(run, t_wall):
    mu = [r for r in rows(G / f"identification/{run}/raw/mu_commanded.csv") if r["schedule"] != "restore"]
    return ROAD * np.interp(t_wall, [float(r["t_s"]) for r in mu], [float(r["commanded_tire_friction"]) for r in mu])


def raceline():
    d = np.genfromtxt(ROOT / "data/traj_race_cl.csv", delimiter=";", comments="#")
    return d[:, 1], d[:, 2], d[:, 4]


def save(fig, name):
    fig.savefig(OUT / name)
    plt.close(fig)
    print("wrote", name)


def fig_tire_constant():
    runs = [("ours", "SIGMA", BLUE, "-"), ("Baseline-NN-MSE", "Baseline-NN-MSE", ORANGE, "--"),
            ("bl-clip", "Baseline-clip", PURPLE, "-.")]
    fig, axes = plt.subplots(1, 2, figsize=(6.3, 2.7), sharey=True, constrained_layout=True)
    for ax, axle in zip(axes, ("front", "rear")):
        for i, (run, label, color, ls) in enumerate(runs):
            d = [r for r in rows(G / f"identification/{run}/pacejka_identified_vs_nominal.csv") if r["axle"] == axle]
            a = np.array([float(r["alpha_rad"]) for r in d])
            fz = float(d[0]["fz_N"])
            keep = a >= 0
            if i == 0:
                ax.plot(np.degrees(a[keep]), np.array([float(r["fy_nominal_N"]) for r in d])[keep] / fz,
                        color="black", lw=1.8, label=r"plant (PhysX), $\mu = 0.70$")
            ax.plot(np.degrees(a[keep]), np.array([float(r["fy_identified_N"]) for r in d])[keep] / fz,
                    color=color, ls=ls, lw=1.3, label=label)
        ax.set_title(f"({'a' if axle == 'front' else 'b'}) {axle} axle", fontsize=9)
        ax.set_xlabel(r"slip angle $\alpha$ (deg)")
        ax.set_xlim(0, 11.5)
        ax.set_ylim(0, 2.75)
    axes[0].set_ylabel(r"$F_y / F_z$")
    axes[0].legend(loc="upper left", ncol=2, fontsize=7.5, columnspacing=1.0, handlelength=2.2)
    save(fig, "res_tire_constant.pdf")


def fig_ey_hist_constant():
    fig, ax = plt.subplots(figsize=(4.6, 2.7), constrained_layout=True)
    for run, name, color in (("ours", "SIGMA", BLUE), ("Baseline-NN-MSE", "Baseline-NN-MSE", ORANGE),
                             ("bl-clip", "Baseline-clip", PURPLE)):
        c = controller(run)
        e = np.abs(c["e_y_m"][c["state"] == "RUNNING_MPC"])
        ax.hist(e, bins=np.linspace(0, 0.4, 41), histtype="step", lw=1.4, color=color, density=True,
                label=f"{name} (RMS {np.sqrt(np.mean(e**2)):.3f} m)")
    ax.set_xlabel(r"$|e_y|$ under MPC (m)")
    ax.set_ylabel("probability density (1/m)")
    ax.legend()
    save(fig, "res_ey_hist_constant.pdf")


def set_times(run):
    """Simulated run time of each identified set, from the step changes of the identified D."""
    nums = json.load(open(DATA / "numbers.json"))[run]
    off = CLOCK * nums["first_identified_recut_t"]
    m = [r for r in rows(G / f"identification/{run}/friction_mu_timeseries.csv") if r["signal"] == "front_mu"]
    t = np.array([float(r["t_s"]) for r in m]) + off
    gt = np.array([float(r["ground_truth"]) for r in m])
    est = np.array([float(r["estimate"]) for r in m])
    change = np.r_[0, np.where(np.abs(np.diff(est)) > 1e-6)[0] + 1]
    return t, gt, est, t[change]


def fig_mu_decay():
    rev = json.load(open(DATA / "revision_numbers.json"))
    fig, axes = plt.subplots(1, 2, figsize=(6.3, 2.7), constrained_layout=True)
    ax = axes[0]
    for run, name, color, ls in (("ours-decay-mu", "SIGMA, run 1", BLUE, "-"),
                                 ("Baseline-NN-MSE-decay-mu", "Baseline-NN-MSE", ORANGE, "--")):
        t, gt, est, _ = set_times(run)
        if run == "ours-decay-mu":
            ax.plot(t, gt, color="black", lw=1.4, label=r"plant $\mu$")
        dep = json.load(open(DATA / "run_summary.json"))[run].get("departure_sim")
        keep = t <= dep if dep else np.ones_like(t, bool)
        ax.step(t[keep], est[keep], where="post", color=color, ls=ls, lw=1.3, label=f"identified $D$, {name}")
    ax.set_xlabel("simulated time (s)")
    ax.set_ylabel(r"$\mu$, $D$")
    ax.set_ylim(0.3, 2.1)
    ax.legend(loc="center right", bbox_to_anchor=(1.0, 0.62), fontsize=7)
    ax.set_title("(a) peak friction", fontsize=9)
    ax = axes[1]
    _, _, _, ts = set_times("ours-decay-mu")
    sets = rev["ours-decay-mu"]["sets"]
    n = min(len(ts), len(sets))
    ax.step(ts[:n], [s["front"]["BCD"] for s in sets[:n]], where="post", color=BLUE, lw=1.3, label="identified, front")
    ax.step(ts[:n], [s["rear"]["BCD"] for s in sets[:n]], where="post", color=BLUE, ls="--", lw=1.3, label="identified, rear")
    ax.axhline(14.09, color="black", lw=1.0, label="plant, front")
    ax.axhline(14.35, color="black", lw=1.0, ls="--", label="plant, rear")
    ax.set_ylim(8, 16)
    ax.set_xlabel("simulated time (s)")
    ax.set_ylabel(r"$BCD$ (1/rad)")
    ax.legend(loc="lower right", fontsize=7, ncol=2)
    ax.set_title("(b) cornering stiffness, SIGMA run 1", fontsize=9)
    save(fig, "res_mu_decay.pdf")


def budget(run):
    gb = grip_budget_log.read(str(G / f"control/{run}/raw/adaptive_stack.log"))
    t = np.array([r["t_run_s"] for r in gb])
    get = lambda k: np.array([r[k] for r in gb])
    return t, get


def fig_grip_decay():
    fig, axes = plt.subplots(2, 1, figsize=(6.3, 4.6), constrained_layout=True)
    summ = json.load(open(DATA / "run_summary.json"))
    for ax, (run, name, color) in zip(axes, (("ours-decay-mu", "SIGMA, run 1", BLUE),
                                             ("Baseline-NN-MSE-decay-mu", "Baseline-NN-MSE", ORANGE))):
        tw, get = budget(run)
        dep = summ[run].get("departure_sim")
        end = (dep / CLOCK) if dep else tw[-1]
        k = tw <= end
        tt = np.linspace(0, end, 400)
        ax.plot(CLOCK * tt, 9.81 * plant_mu(run, tt), color="black", lw=1.3, label=r"plant $\mu g$")
        ax.step(CLOCK * tw[k], get("grip_ceiling_mps2")[k], where="post", color=GREY, ls=":", lw=1.3, label=r"identified ceiling $a_P$")
        ax.step(CLOCK * tw[k], get("lateral_cap_mps2")[k], where="post", color=color, lw=1.4, label=r"lateral cap $a_{\mathrm{lat}}$")
        ax.step(CLOCK * tw[k], get("reference_peak_mps2")[k], where="post", color="black", ls="--", lw=0.9,
                label=r"reference peak $\max v^2|\kappa|$")
        if dep:
            ax.axvline(dep, color=RED, lw=0.8)
            ax.text(dep, 0.4, "departure ", color=RED, fontsize=7, va="bottom", ha="right")
        ax.set_title(f"({'a' if run.startswith('ours') else 'b'}) {name}", fontsize=9)
        ax.set_ylabel(r"lateral acc. (m/s$^2$)")
        ax.set_ylim(0, 10.5 if run.startswith("ours") else 21)
        ax.set_xlim(0, CLOCK * (tw[-1] if not dep else end) * 1.02)
    axes[1].set_xlabel("simulated time (s)")
    axes[0].legend(loc="upper right", ncol=2, fontsize=7)
    save(fig, "res_grip_decay.pdf")


ABLATION = [("abl-full", "full", "black"), ("abl-no-fastmu", r"no fast $\mu$", PURPLE),
            ("abl-no-sigma", "no tightening", "#11a579"), ("abl-no-shape", "no shape", "#e68310"),
            ("abl-no-axle", "no axle factor", "#1f78b4"), ("abl-no-ellipse", "no ellipse", "#a6761d"),
            ("abl-no-grip-budget", "no grip budget", RED)]


def fig_ablation_rho():
    fig, ax = plt.subplots(figsize=(6.3, 3.0), constrained_layout=True)
    for arm, label, color in ABLATION:
        c = controller(arm)
        tw, get = budget(arm)
        rp = get("reference_peak_mps2")
        mpc = c["state"] == "RUNNING_MPC"
        off = np.where(mpc & (np.abs(c["e_y_m"]) > 1.0))[0]
        end = c["t_run_s"][off[0]] if len(off) else c["t_run_s"][-1]
        keep = mpc & (c["t_run_s"] <= end)
        t = c["t_run_s"][keep]
        k = np.clip(np.searchsorted(tw, t, side="right") - 1, 0, None)
        rho = rp[k] / (9.81 * plant_mu(arm, t))
        ax.plot(CLOCK * t, rho, color=color, lw=1.1, label=label)
        if len(off):
            ax.plot(CLOCK * end, rho[-1], "x", color=color, ms=7, mew=1.8)
    ax.axhline(1.0, color="black", lw=0.8, ls="--")
    ax.set_xlabel("simulated time (s)")
    ax.set_ylabel(r"$\rho_{\mathrm{ref}}$")
    ax.set_ylim(0.4, 1.05)
    ax.legend(ncol=4, loc="lower center", bbox_to_anchor=(0.5, 1.0), fontsize=7)
    save(fig, "res_ablation_rho.pdf")


def fig_departures():
    summ = json.load(open(DATA / "run_summary.json"))
    x, y, k = raceline()
    groups = {"SIGMA (integrated)": ("o", BLUE), "ablation arm": ("^", GREEN),
              "no grip budget": ("X", RED), "Oracle": ("*", PURPLE), "Baseline-NN-MSE": ("s", ORANGE)}
    deps = []
    for run, o in summ.items():
        if "departure_sim" not in o or o["completed"] or run == "stall-decay-mu":
            continue
        g = ("no grip budget" if "grip-budget" in run else "Oracle" if run.startswith("oracle")
             else "Baseline-NN-MSE" if run.startswith("Baseline") else "ablation arm" if run.startswith("abl-no")
             else "SIGMA (integrated)")
        c = controller(run)
        i = int(np.searchsorted(c["t"], o["departure_sim"]))
        place = o["departure_place"] if o["departure_place"] in ("bump", "marginal corner") else "elsewhere"
        deps.append((g, c["pos_x_m"][i], c["pos_y_m"][i], o["departure_mu"], place))
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(6.3, 3.9), constrained_layout=True, gridspec_kw={"width_ratios": [1, 1.25]})
    ax.plot(x, y, color="#bbbbbb", lw=2.0, solid_capstyle="round", zorder=1)
    for place, (px, py), ha in (("bump", BUMP, "left"), ("marginal corner", CORNER, "right")):
        n = sum(d[4] == place for d in deps)
        ax.plot(px, py, "o", ms=6 + 1.6 * n, mfc="none", mec=RED, mew=1.4, zorder=3)
        ax.annotate(f"{place}\n{n} departures", (px, py), xytext=(4, -34) if place == "bump" else (16, -30),
                    textcoords="offset points", ha="left", fontsize=7, color=RED,
                    arrowprops=dict(arrowstyle="-", lw=0.6, color=RED))
    for g, px, py, mu, place in deps:
        if place == "elsewhere":
            mk, col = groups[g]
            ax.plot(px, py, mk, color=col, ms=6, mec="white", mew=0.5, zorder=3)
    ax.set_aspect("equal"); ax.set_title("(a) departure places", fontsize=8.5)
    ax.set_ylim(y.min() - 60, y.max() + 120)
    ax.set_xlabel("$x$ (m)", fontsize=8); ax.set_ylabel("$y$ (m)", fontsize=8); ax.tick_params(labelsize=7)
    rows_ = ["bump", "marginal corner", "elsewhere"]
    used, seen = set(), {}
    goff = {"SIGMA (integrated)": -0.3, "ablation arm": -0.05, "Oracle": 0.33, "no grip budget": 0.2, "Baseline-NN-MSE": -0.2}
    for g, px, py, mu, place in sorted(deps, key=lambda d: d[3]):
        mk, col = groups[g]
        n = seen.get((g, place), 0); seen[(g, place)] = n + 1
        yy = rows_.index(place) + goff[g] + 0.1 * n
        bx.plot(mu, yy, mk, color=col, ms=8 if mk == "*" else 6.5, mec="white", mew=0.5,
                label=None if g in used else g, zorder=3)
        used.add(g)
    bx.set_yticks(range(3)); bx.set_yticklabels(rows_, fontsize=7.5)
    bx.set_ylim(2.6, -0.6)
    bx.set_xlim(0.35, 0.70)
    bx.axvline(0.524, color=GREY, lw=0.8, ls=":")
    bx.text(0.527, 2.45, "0.52", fontsize=6.5, color=GREY)
    bx.set_xlabel(r"effective friction at the departure, $\mu$")
    bx.set_title("(b) departure friction by place", fontsize=8.5)
    bx.legend(loc="lower left", fontsize=6.5, handletextpad=0.3, borderaxespad=0.2)
    save(fig, "res_departures.pdf")


def fig_speedmap():
    fig, axes = plt.subplots(1, 2, figsize=(6.3, 3.0), constrained_layout=True)
    norm = plt.Normalize(5, 28)
    for ax, (run, title) in zip(axes, (("ours", "(a) constant surface, lap 3"),
                                       ("ours-decay-mu", r"(b) decaying surface, lap 3 ($\mu \approx 0.43$)"))):
        c = controller(run)
        m = (c["lap_idx"] == 3) & (c["state"] == "RUNNING_MPC")
        p = np.c_[c["pos_x_m"][m], c["pos_y_m"][m]].reshape(-1, 1, 2)
        lc = LineCollection(np.concatenate([p[:-1], p[1:]], axis=1), cmap="viridis", norm=norm, linewidths=2.0)
        lc.set_array(c["v_x_mps"][m][:-1])
        ax.add_collection(lc)
        ax.set_aspect("equal"); ax.autoscale()
        ax.set_title(title, fontsize=9)
        ax.set_xticks([]); ax.set_yticks([]); ax.grid(False)
        for s in ax.spines.values():
            s.set_visible(False)
    cb = fig.colorbar(lc, ax=axes, shrink=0.8, pad=0.01)
    cb.set_label("speed (m/s)")
    save(fig, "res_speedmap.pdf")


def fig_fallback():
    c = controller("stall-decay-mu")
    leave = np.where((c["state"][:-1] == "RUNNING_MPC") & (c["state"][1:] != "RUNNING_MPC"))[0][0] + 1
    ev = rows(G / "control/stall-decay-mu/raw/stall_events.csv")
    # The freeze begins when the MPC stops; the manager notices it one silence timeout later.
    t0 = c["t"][leave] - CLOCK * 1.0
    w = (c["t"] >= t0 - 6) & (c["t"] <= t0 + 40)
    t = c["t"][w] - t0
    names = ["RUNNING_MPC", "SWITCHING_TO_PP", "RUNNING_PP", "SWITCHING_TO_MPC"]
    code = np.array([names.index(s) if s in names else np.nan for s in c["state"][w]])
    fig, axes = plt.subplots(4, 1, figsize=(6.3, 5.4), sharex=True, constrained_layout=True,
                             gridspec_kw={"height_ratios": [0.8, 1, 1, 1]})
    axes[0].step(t, code, where="post", color="black", lw=1.2)
    axes[0].set_yticks(range(4)); axes[0].set_yticklabels(names, fontsize=6.5)
    axes[0].set_ylim(-0.4, 3.4)
    axes[1].plot(t, c["e_y_m"][w], color=BLUE, lw=1.1); axes[1].set_ylabel(r"$e_y$ (m)")
    axes[2].plot(t, c["steering_cmd_rad"][w], color=ORANGE, lw=1.1); axes[2].set_ylabel(r"$\delta_{\mathrm{cmd}}$ (rad)")
    axes[3].plot(t, c["v_x_mps"][w], color=GREEN, lw=1.1); axes[3].set_ylabel(r"$v_x$ (m/s)")
    for ax in axes:
        ax.axvspan(0, CLOCK * 3.0, color=RED, alpha=0.08, lw=0)
    axes[0].text(0.3, 3.05, "MPC frozen", color=RED, fontsize=7)
    axes[3].set_xlabel("simulated time from the freeze (s)")
    for i, a in enumerate(axes):
        a.set_title(f"({'abcd'[i]})", fontsize=8, loc="right", pad=1)
    save(fig, "res_fallback.pdf")


def fig_corner():
    cf = json.load(open(DATA / "corner_fallback.json"))
    summ = json.load(open(DATA / "run_summary.json"))
    fig, ax = plt.subplots(figsize=(4.8, 3.6))
    fig.subplots_adjust(left=0.13, right=0.97, top=0.97, bottom=0.33)
    done = dep = 0
    for run, v in cf.items():
        if run.startswith(("Baseline", "bl-", "oracle", "abl-no-grip")) or summ.get(run, {}).get("surface") != "decaying":
            continue
        for p in v["corner"]:
            if p["t_sim"] < 650 or p["v_allowed"] is None:
                continue
            left_here = summ[run].get("departure_place") == "marginal corner" and not summ[run]["completed"]
            if run == "stall-decay-mu":
                continue
            ax.plot(p["v_allowed"], p["v_apex"], "o" if not left_here else "X", color=RED if left_here else BLUE,
                    ms=7 if left_here else 5, mec="white", mew=0.5,
                    label=("left the track here" if left_here and not dep else
                           "passed" if not left_here and not done else None))
            dep |= left_here; done |= not left_here
    lim = np.array([10.0, 17.0])
    ax.plot(lim, lim, color="black", lw=0.8, ls="--", label="apex speed = allowed")
    v_lo, v_hi = np.sqrt(0.41 * 9.81 / KAPPA_MC), np.sqrt(0.44 * 9.81 / KAPPA_MC)
    ax.axhspan(v_lo, v_hi, color=GREY, alpha=0.18, lw=0, label=r"plant steady limit, $\mu = 0.41$--$0.44$")
    ax.set_xlim(10.0, 13.0); ax.set_ylim(12.0, 16.6)
    ax.set_xlabel(r"apex speed allowed by the lateral cap, $\sqrt{a_{\mathrm{lat}}/\kappa}$ (m/s)")
    ax.set_ylabel("achieved apex speed (m/s)")
    fig.legend(*ax.get_legend_handles_labels(), loc="lower center", ncol=2, fontsize=7, bbox_to_anchor=(0.55, 0.0))
    save(fig, "res_corner.pdf")


def fig_gg():
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import bag_analysis as b
    run = "ours-decay-mu-r7"
    d = b.read(G / f"control/{run}/raw/bag", ["/sim/feedback/tire_forces"])
    tf = d["/sim/feedback/tire_forces"]
    mu = np.array([m.tire_friction[0] for _, m in tf])
    ay = np.array([sum(m.lateral_force) for _, m in tf]) / 255.0
    ax_ = np.array([sum(m.longitudinal_force) for _, m in tf]) / 255.0
    moving = np.array([sum(abs(f) for f in m.lateral_force) > 1.0 for _, m in tf])
    fig, axes = plt.subplots(1, 2, figsize=(6.3, 3.7), sharey=True, constrained_layout=True)
    th = np.linspace(0, 2 * np.pi, 200)
    for ax, (lo, hi, title) in zip(axes, ((0.62, 0.69, r"(a) $\mu$ = 0.69 to 0.62"), (0.41, 0.47, r"(b) $\mu$ = 0.47 to 0.41"))):
        m = (mu >= lo) & (mu <= hi) & moving
        ax.plot(ay[m], ax_[m], ".", ms=1.2, color=BLUE, alpha=0.35, rasterized=True)
        for mu_c, ls in ((hi, "-"), (lo, "--")):
            ax.plot(mu_c * 9.81 * np.cos(th), mu_c * 9.81 * np.sin(th), color="black", lw=1.0, ls=ls,
                    label=fr"$\mu g$, $\mu = {mu_c:.2f}$")
        ax.set_aspect("equal")
        ax.set_xlim(-9, 9); ax.set_ylim(-9, 9)
        ax.set_xlabel(r"$\sum F_y / m$ (m/s$^2$)")
        ax.set_title(title, fontsize=9)
        ax.legend(loc="upper right", fontsize=6.5, handlelength=1.6, borderaxespad=0.1)
    axes[0].set_ylabel(r"$\sum F_x / m$ (m/s$^2$)")
    save(fig, "res_gg.pdf")


if __name__ == "__main__":
    which = sys.argv[1:]
    for name, fn in [("tire", fig_tire_constant), ("eyhist", fig_ey_hist_constant), ("mu", fig_mu_decay),
                     ("grip", fig_grip_decay), ("abl", fig_ablation_rho), ("dep", fig_departures),
                     ("speed", fig_speedmap), ("fallback", fig_fallback), ("corner", fig_corner), ("gg", fig_gg)]:
        if not which or name in which:
            fn()
