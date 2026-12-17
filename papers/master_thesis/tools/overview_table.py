"""Writes the run tables of Chapter 7 from ../data/run_summary.json.

Chapters/ch7_overview_table.tex  identifier, oracle and isolation arms
Chapters/ch7_repeats_table.tex   every run of the integrated configuration, decaying surface
Chapters/ch7_ablation_table.tex  the ablation arms, two runs each
Times are simulated (plant) time. Usage: python3 overview_table.py
"""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
S = json.load(open(ROOT / 'data' / 'run_summary.json'))

IDENT = [
    ('ours', r'\sigmaarm{}'), ('Baseline-NN-MSE', r'\basearm{}'), ('bl-clip', r'\textsc{Baseline-clip}'),
    ('oracle', r'\textsc{Oracle}'),
    ('ours-decay-mu', r'\sigmaarm{} (run 1)'), ('Baseline-NN-MSE-decay-mu', r'\basearm{}'),
    ('bl-fastmu-decay-mu', r'\textsc{Baseline-fast-mu}'), ('sigma-nu0-decay-mu', r'\sigmaarm{}-$\nu$0'),
    ('oracle-decay-mu-v2', r'\textsc{Oracle}'), ('oracle-decay-mu-v2-r2', r'\textsc{Oracle}, repeat 1'),
    ('oracle-decay-mu', r'\textsc{Oracle}, repeat 2'),
]
REPEATS = [('ours-decay-mu', '1'), ('ours-decay-mu-r4', '2'), ('ours-decay-mu-r6', '3'), ('ours-decay-mu-r7', '4'),
           ('ours-decay-mu-r2', '5'), ('ours-decay-mu-r3', '6'), ('ours-decay-mu-r5', '7'), ('abl-full', '8'),
           ('rrate1000-decay-mu', r'$R_\Delta[\delta] = 1000$'), ('rrate1000-decay-mu-r2', r'$R_\Delta[\delta] = 1000$'),
           ('stall-decay-mu', 'forced fall-back')]
ABL = [('no-fastmu', 'MPC-no-fast-mu'), ('no-sigma', 'MPC-no-sigma'), ('no-shape', 'MPC-no-shape'),
       ('no-axle', 'MPC-no-axle'), ('no-ellipse', 'MPC-no-ellipse'), ('no-grip-budget', 'MPC-no-grip-budget')]


def outcome(o):
    if o['completed'] and 'departure_sim' in o:
        return f"3/3, excursion at {o['departure_place']}"
    if o['completed']:
        return '3/3'
    if 'departure_sim' not in o:
        return f"{len(o['laps_sim'])}/3"
    return (f"dep.\\ lap {o['departure_lap']}, {o['departure_place']}, "
            f"$\\mu$ {o['departure_mu']:.2f}")


def laps(o):
    return ', '.join(f'{x:.0f}' for x in o['laps_sim'][:3]) if o['laps_sim'] and o['laps_sim'][0] < 1000 else '--'


def f(x, fmt):
    return '--' if x is None else fmt.format(x)


def row(o, label, extra=None):
    cells = [label] + ([extra] if extra is not None else []) + [
        outcome(o), laps(o), f(o['rms_ey'], '{:.3f}'), f(o['max_rho'], '{:.2f}'), f(o['grip_vehicle_p99'], '{:.2f}')]
    return ' & '.join(cells) + r'\\'


HEAD = (r'Outcome & Laps (\si{\second}) & RMS $e_y$ (\si{\meter}) & max $\rho_{\mathrm{ref}}$ & '
        r'grip use $P_{99}$\\')


def table(path, caption, short, label, rows, first_col, spec, extra_head=''):
    body = '\n'.join(rows)
    tex = rf"""\begin{{table}}[htbp]
\caption[{short}]{{{caption}}}
\label{{{label}}}
\centering
\footnotesize
\setlength{{\tabcolsep}}{{3pt}}
\begin{{tabular}}{{{spec}}}
\toprule
{first_col} & {extra_head}{HEAD}
\midrule
{body}
\bottomrule
\end{{tabular}}
\end{{table}}
"""
    (ROOT / 'Chapters' / path).write_text(tex)


def main():
    note = (r' Outcome gives the place and the plant''s effective friction of a departure (first MPC sample with $|e_y| > \SI{1}{\meter}$). '
            r'Laps are in simulated time. RMS $e_y$ and max $\rho_{\mathrm{ref}}$ are taken over the MPC samples before any departure; '
            r'grip use is the realised $|F_{y,f} + F_{y,r}|/(\mu m g)$ over the same window, from the plant''s wheel forces.')
    rows, surface = [], None
    for k, lab in IDENT:
        if k not in S:
            continue
        o = S[k]
        if o['surface'] != surface:
            surface = o['surface']
            rows.append(rf'\multicolumn{{6}}{{@{{}}l}}{{\textit{{{surface.capitalize()} surface}}}}\\')
        rows.append(row(o, lab))
    table('ch7_overview_table.tex',
          'Identifier comparison and isolation arms, one run each unless stated.' + note,
          'Identifier comparison and isolation arms', 'tab:ch7-overview', rows, 'Arm',
          '@{}p{3.1cm}p{3.6cm}lccc@{}')
    rows = [row(S[k], lab) for k, lab in REPEATS if k in S]
    table('ch7_repeats_table.tex',
          r'Every run of the integrated configuration on the decaying surface. Runs 1 to 8 are identical configurations, run 8 being the \texttt{MPC-full} arm of the ablation; two further runs use the development steering-rate penalty, and one has the MPC frozen at the marginal corner (Section~\ref{sec:ch7-fallback}).' + note,
          'All runs of the integrated configuration, decaying surface', 'tab:ch7-repeats', rows, 'Run',
          '@{}p{2.6cm}p{3.6cm}lccc@{}')
    rows = []
    for k, lab in ABL:
        for suffix, rep in (('', '1'), ('-r2', '2')):
            name = f'abl-{k}{suffix}'
            if name in S:
                rows.append(row(S[name], rf'\texttt{{{lab}}}' if rep == '1' else '', rep))
    table('ch7_ablation_table.tex',
          r'Controller ablation on the decaying surface, two runs per arm. The full budget is runs 1 to 8 of Table~\ref{tab:ch7-repeats}.' + note,
          'Controller ablation, two runs per arm', 'tab:ch7-ablation', rows, 'Arm',
          '@{}p{3.05cm}cp{3.2cm}lccc@{}', extra_head='Run & ')


if __name__ == '__main__':
    main()
