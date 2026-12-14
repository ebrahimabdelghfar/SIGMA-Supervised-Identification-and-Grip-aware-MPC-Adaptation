"""Draws the Chapter 7 figures from the benchmark CSVs under graphs/, in the thesis style.

Each figure is skipped with a message when its input runs are not on disk yet.
"""
import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
G = ROOT / "graphs"
OUT = Path(__file__).resolve().parents[1] / "Figures"
sys.path.insert(0, str(ROOT / "src/benchmark_runner"))
import grip_budget_log  # noqa: E402

plt.rcParams.update({"font.family": "serif", "mathtext.fontset": "cm", "font.size": 9,
                     "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "grid.alpha": 0.25, "legend.frameon": False,
                     "legend.fontsize": 8})
BLUE, ORANGE, GREY, RED = "#1f5aa6", "#d9822b", "#555555", "#b00020"
ETA, MU0, ROAD = 1e-3, 1.0, 0.70


def rows(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def need(*paths):
    missing = [p for p in paths if not Path(p).exists()]
    if missing:
        print("skip:", missing[0])
    return not missing


def controller(run):
    c = rows(G / f"control/{run}/raw/controller.csv")
    col = lambda k: np.array([float(r[k]) if r[k] else np.nan for r in c])
    return {k: col(k) for k in ("t_run_s", "e_y_m", "heading_error_rad", "v_x_mps", "steering_cmd_rad",
                               "speed_cmd_mps", "mpc_solve_time_ms", "pos_x_m", "pos_y_m", "lap_idx")} | \
        {"state": np.array([r["state"] for r in c])}


def plant_mu(run, t):
    """Effective plant friction at wall-clock run times t, from the commanded schedule."""
    mu = [r for r in rows(G / f"identification/{run}/raw/mu_commanded.csv") if r["schedule"] != "restore"]
    mt = np.array([float(r["t_s"]) for r in mu])
    mv = np.array([float(r["commanded_tire_friction"]) for r in mu])
    return ROAD * np.interp(t, mt, mv)


def fig_tire_constant():
    f = G / "cmp_ours_vs_baseline_constant_mu/pacejka_identified_vs_nominal_by_scenario.csv"
    if not need(f):
        return
    data = rows(f)
    fig, axes = plt.subplots(1, 2, figsize=(6.2, 2.6), sharey=True, constrained_layout=True)
    styles = {"SIGMA": (BLUE, "-", r"\texttt{SIGMA}"), "Baseline-NN-MSE": (ORANGE, "--", "Baseline")}
    for ax, axle in zip(axes, ("front", "rear")):
        for scen in sorted({r["scenario"] for r in data}):
            pts = [(float(r["alpha_rad_or_coefficient"]), float(r["value"])) for r in data
                   if r["scenario"] == scen and r["series"] == axle]
            pts = [p for p in pts if p[0] >= 0]
            if not pts:
                continue
            a, fy = np.array(pts).T
            if scen.startswith("Ground"):
                ax.plot(np.degrees(a), fy / 1000, color="black", lw=1.6, label=r"plant (PhysX, $\mu=0.70$)")
            else:
                color, ls, _ = styles.get(scen, (GREY, ":", scen))
                ax.plot(np.degrees(a), fy / 1000, color=color, ls=ls, lw=1.3,
                        label="SIGMA" if scen == "SIGMA" else "Baseline-NN-MSE")
        ax.set_title(f"({'a' if axle == 'front' else 'b'}) {axle} axle", fontsize=9)
        ax.set_xlabel(r"slip angle $\alpha$ (deg)")
        ax.set_xlim(0, 11.5)
    axes[0].set_ylabel(r"$F_y$ (kN)")
    axes[1].legend(loc="lower right")
    fig.savefig(OUT / "res_tire_constant.pdf")


def fig_mu_decay(runs=(("ours-decay-mu", "SIGMA", BLUE), ("Baseline-NN-MSE-decay-mu", "Baseline-NN-MSE", ORANGE))):
    paths = [G / f"identification/{r}/friction_mu_timeseries.csv" for r, _, _ in runs]
    if not need(*paths):
        return
    fig, axes = plt.subplots(1, len(runs), figsize=(6.2, 2.5), constrained_layout=True)
    for ax, (run, name, color), p in zip(axes, runs, paths):
        m = [r for r in rows(p) if r["signal"] == "front_mu"]
        t = np.array([float(r["t_s"]) for r in m])
        ax.plot(t, [float(r["ground_truth"]) for r in m], color="black", lw=1.2, label=r"plant $\mu$")
        ax.step(t, [float(r["estimate"]) for r in m], where="post", color=color, lw=1.3, ls="--",
                label=r"identified $D$")
        ax.set_title(name, fontsize=9)
        ax.set_xlabel("simulation time (s)")
        ax.set_ylim(0.3, 2.1 if "Baseline" in run else 1.1)
    axes[0].set_ylabel(r"$\mu$, $D$")
    axes[0].legend(loc="upper right")
    fig.savefig(OUT / "res_mu_decay.pdf")


def fig_grip_decay():
    f = G / "cmp_ours_vs_baseline_decay_mu/grip_budget_timeseries_by_scenario.csv"
    if not need(f):
        return
    data = rows(f)
    runs = [("SIGMA-decay-mu", "SIGMA", BLUE), ("Baseline-NN-MSE-decay-mu", "Baseline-NN-MSE", ORANGE)]
    fig, axes = plt.subplots(2, 1, figsize=(6.2, 4.4), sharex=False, constrained_layout=True)
    for ax, (scen, name, color) in zip(axes, runs):
        def series(s):
            pts = [(float(r["t_s"]), float(r["value_mps2"])) for r in data if r["scenario"] == scen and r["series"] == s]
            return np.array(pts).T if pts else (np.array([]), np.array([]))
        t, v = series("plant_mu_g"); ax.plot(t, v, color="black", lw=1.2, label=r"plant $\mu g$")
        t, v = series("grip_ceiling_mps2"); ax.step(t, v, where="post", color=GREY, ls=":", lw=1.2, label="identified ceiling $a_P$")
        t, v = series("lateral_cap_mps2"); ax.step(t, v, where="post", color=color, lw=1.4, label=r"lateral cap $a_{\mathrm{lat}}$")
        t, v = series("reference_peak_mps2"); ax.step(t, v, where="post", color="black", ls="--", lw=0.9, label=r"reference peak $\max v^2|\kappa|$")
        ax.set_title(name, fontsize=9)
        ax.set_ylabel(r"lateral acc. (m/s$^2$)")
        ax.set_ylim(0, 10.5 if scen.startswith("SIGMA") else 21)
    axes[1].set_xlabel("run time (s)")
    axes[0].legend(loc="upper right", ncol=2)
    fig.savefig(OUT / "res_grip_decay.pdf")


def fig_ablation_rho(arms):
    have = [a for a in arms if (G / f"control/{a[0]}/raw/controller.csv").exists()]
    if len(have) < 2:
        print("skip: ablation"); return
    fig, ax = plt.subplots(figsize=(6.2, 2.8), constrained_layout=True)
    for arm, label, color in have:
        c = controller(arm)
        gb = grip_budget_log.read(str(G / f"control/{arm}/raw/adaptive_stack.log"))
        if not gb:
            continue
        rt = np.array([r["t_run_s"] for r in gb]); rp = np.array([r["reference_peak_mps2"] for r in gb])
        mpc = c["state"] == "RUNNING_MPC"
        off = np.where(mpc & (np.abs(c["e_y_m"]) > 1.0))[0]
        end = c["t_run_s"][off[0]] if len(off) else c["t_run_s"][-1]
        keep = mpc & (c["t_run_s"] <= end)
        t = c["t_run_s"][keep]
        k = np.clip(np.searchsorted(rt, t, side="right") - 1, 0, None)
        rho = rp[k] / (9.81 * plant_mu(arm, t))
        ax.plot(t, rho, color=color, lw=1.2, label=label)
        if len(off):
            ax.plot(end, rho[-1], "x", color=color, ms=8, mew=2)
    ax.axhline(1.0, color="black", lw=0.8, ls="--")
    ax.set_xlabel("run time (s)")
    ax.set_ylabel(r"$\rho_{\mathrm{ref}}$")
    ax.legend(ncol=4, loc="lower center", bbox_to_anchor=(0.5, 1.0), fontsize=7)
    fig.savefig(OUT / "res_ablation_rho.pdf")


def fig_ey_hist_constant():
    f = G / "cmp_ours_vs_baseline_constant_mu/e_y_error_hist_by_scenario.csv"
    if not need(f):
        return
    fig, ax = plt.subplots(figsize=(4.2, 2.6), constrained_layout=True)
    for run, name, color in (("ours", "SIGMA", BLUE), ("Baseline-NN-MSE", "Baseline-NN-MSE", ORANGE)):
        c = controller(run)
        e = np.abs(c["e_y_m"][c["state"] == "RUNNING_MPC"])
        ax.hist(e, bins=np.linspace(0, 0.35, 36), histtype="step", lw=1.4, color=color, density=True, label=name)
    ax.set_xlabel(r"$|e_y|$ under MPC (m)")
    ax.set_ylabel("density")
    ax.legend()
    fig.savefig(OUT / "res_ey_hist_constant.pdf")


ABLATION = [("abl-full", "full", "black"), ("abl-no-fastmu", "no fast $\\mu$", "#7f3c8d"),
            ("abl-no-sigma", "no tightening", "#11a579"), ("abl-no-shape", "no shape", "#e68310"),
            ("abl-no-axle", "no axle factor", "#1f78b4"), ("abl-no-ellipse", "no ellipse", "#a6761d"),
            ("abl-no-grip-budget", "no grip budget", RED)]

if __name__ == "__main__":
    fig_tire_constant()
    fig_mu_decay()
    fig_grip_decay()
    fig_ey_hist_constant()
    fig_ablation_rho(ABLATION)
