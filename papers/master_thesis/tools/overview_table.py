"""Writes Chapters/ch7_overview_table.tex from the JSON that thesis_numbers.py prints.

Usage: python3 thesis_numbers.py > numbers.json && python3 overview_table.py numbers.json
"""
import json
import sys
from pathlib import Path

RUNS = [  # (graphs name, label, surface)
    ("ours", r"\sigmaarm{}", "constant"),
    ("Baseline-NN-MSE", r"\basearm{}", "constant"),
    ("ours-decay-mu", r"\sigmaarm{} run 1", "decaying"),
    ("ours-decay-mu-r4", r"\sigmaarm{} run 2", "decaying"),
    ("Baseline-NN-MSE-decay-mu", r"\basearm{}", "decaying"),
    ("abl-full", r"\texttt{MPC-full}", "decaying"),
    ("abl-no-fastmu", r"\texttt{MPC-no-fast-mu}", "decaying"),
    ("abl-no-sigma", r"\texttt{MPC-no-sigma}", "decaying"),
    ("abl-no-shape", r"\texttt{MPC-no-shape}", "decaying"),
    ("abl-no-axle", r"\texttt{MPC-no-axle}", "decaying"),
    ("abl-no-ellipse", r"\texttt{MPC-no-ellipse}", "decaying"),
    ("abl-no-grip-budget", r"\texttt{MPC-no-grip-budget}", "decaying"),
]


def row(o, label, surface):
    laps = ", ".join(f"{t:.1f}" for t in o["laps"])
    dep = o["first_ey_gt_1m_mpc"]
    pre = o["pre_departure"]
    handover = next((t for t, s in o["transitions"] if s == "RUNNING_MPC"), None)
    outcome = "3/3 laps" if dep is None and len(o["laps"]) >= 3 else \
        f"left track at {dep:.0f}\\,s, $\\mu={o['plant_mu_at_departure']:.2f}$"
    return (f"{label} & {surface} & {laps} & {handover:.0f} & {pre['rms_ey']:.3f} & "
            f"{pre['max_rho']:.2f} & {o['mpc_updated']} & {outcome}\\\\")


def main(path):
    data = json.load(open(path))
    lines = [r"\begin{table}[htbp]",
             r"\caption[Outcome of the reported evaluation runs]{Outcome of the evaluation runs reported in this chapter. Handover is the time of entry into \texttt{RUNNING\_MPC}; the RMS lateral error and the largest $\rho_{\mathrm{ref}}$ are taken over the MPC samples before any departure; sets is the number of coefficient sets the MPC admitted.}",
             r"\label{tab:ch7-overview}", r"\centering", r"\scriptsize", r"\setlength{\tabcolsep}{2.5pt}",
             r"\begin{tabular}{@{}llp{2.1cm}rrrrp{2.7cm}@{}}", r"\toprule",
             r"Run & Surface & Lap times (s) & Hand- & RMS $e_y$ & $\max$ & Sets & Outcome\\", r"& & & over (s) & (m) & $\rho_{\mathrm{ref}}$ & &\\",
             r"\midrule"]
    for name, label, surface in RUNS:
        if name in data:
            lines.append(row(data[name], label, surface))
    lines += [r"\bottomrule", r"\end{tabular}", r"\end{table}"]
    out = Path(__file__).resolve().parents[1] / "Chapters" / "ch7_overview_table.tex"
    out.write_text("\n".join(lines) + "\n")
    print(out)


if __name__ == "__main__":
    main(sys.argv[1])
