# Handoff: MSc thesis "SIGMA" (2026-12-13)

This file records everything done in the session that started the MSc thesis, so a later session can continue without the chat. Read it together with docs/handoff_rwd_stability.md, which describes the rear-wheel-drive fixes the thesis reports. Nothing from this session is committed. The user commits and pushes themselves, and Claude must not add a Co-Authored-By line.

## 1. The request

The user asked for an MSc thesis (Faculty of Engineering, Ain Shams University, Mechatronics Engineering Department) covering:

- the identification manuscript in papers/international_journal_control_dynamics/submission/;
- the controller manuscript in papers/international_journal_control_dynamics/submission_control/;
- the rear-wheel-drive fixes of docs/handoff_rwd_stability.md;
- the simulator and the car, which the user built (~/Carla_ASU_Bridge).

Standing instructions from the user:

- Research how a master thesis is written and whether the faculty has a LaTeX template.
- Use the humanizer skill when writing prose.
- Write the thesis in papers/master_thesis/ and design a cover in papers/master_thesis/logo/.
- Regenerate graphs/ with `make run_benchmark_scenarios`, because the existing graphs predate the RWD fixes.
- Claude may run the simulator with `make launch_carla_sim` in ~/Carla_ASU_Bridge (a lifecycle node), but headless and never above the 180 W charger limit.
- Take screenshots and make graphs as needed.
- Ask the user whenever something needs a decision.

## 2. Decisions the user made (do not re-ask)

| Topic | Decision |
|---|---|
| Steering-lag model | `limits.steering_tau_s: 0` for the reruns (set in src/mpc_path_tracking/config/mpc_path_tracking.yaml) |
| Reruns | All three sets: SIGMA and baseline on constant and decaying friction, the seven `abl-*` arms, and the identification evaluation (which comes out of the same runs) |
| Arabic pages | Skipped; the thesis is English only although the old regulation asks for an Arabic title page and summary |
| AI declaration | Included, in the faculty's wording, on the Statement page |
| Title | "SIGMA: Supervised Identification and Grip-aware MPC Adaptation for Full-Scale Autonomous Race Car Path Tracking" |
| `ours` label | Renamed to SIGMA in the figures (`label: SIGMA` and `SIGMA-decay-mu` in scenarios.yaml; graph directory names unchanged) |
| Outline | 1 Introduction, 2 Background and literature, 3 Simulation platform and vehicle, 4 Identification, 5 Supervised grip-aware MPC with the RWD fixes, 6 Experimental methodology, 7 Results and discussion, 8 Conclusions; Appendix A interface, B reproducibility and parameters, C identification design studies |
| Supervisors | All three co-authors, in rank order: Prof. Mohamed Abdelaziz (Professor, Automotive Engineering Department, Vice Dean for Education and Student Affairs), Assoc. Prof. Sherif Said (University of Sharjah), Dr. Mohamed Elshalakani (Assistant Professor) |
| Student data | Full name Ebrahim Abdelghfar Ebrahim; born 21 June 1999 in Cairo; BSc in Mechatronics Engineering, Ain Shams University, 2023; current job Robotic Simulation Engineer |
| Publications | Both IJDC manuscripts listed as "under review, 2026" |
| Degree wording | The user wrote "Master of Science in Mechatronics Engineering Department)". It was implemented as "Master of Science in Mechatronics Engineering", without the parenthetical department line. The user was asked to confirm and has not answered yet |
| Acknowledgment | Supervisors and parents only; ends with "This thesis is dedicated to them." The lab and ASURT lines were removed |
| Repeat runs | After abl-full spun, the user chose to report honestly and add three more SIGMA decay repeats; no controller change |
| R_rate | The evaluation ran `steering_tau_s: 0` with `cost.R_rate: [2500, 50]`, a combination never run before (development run 6 used 1000). The user chose to keep the results and report them; no rerun with 1000 |
| Figure style | The user flagged Figure 3.1: a white box behind `mpc/update_params` and the "state feedback" label crossing an arrow. The user wants clean car renders without HUD overlays, optionally annotated with dimensions, and the README architecture figure in the thesis |

A memory file records the core decisions: ~/.claude/projects/-home-ebrahim-Ebrahim-Master-Thesis-repo/memory/master-thesis-decisions.md.

## 3. Faculty template and rules (research results)

- **Documents Center:** https://eng.asu.edu.eg/2762290 lists a Word template, a LaTeX template on Overleaf (https://www.overleaf.com/latex/templates/thesis-template-faculty-of-engineering-ain-shams-university/ykvrxppdjqmz, dated January 2026, based on the Sunil Patel "Masters/Doctoral Thesis" class v1.43), and "Guidelines for Thesis Formatting".
- **Overleaf download:** the template needs a login to download. The user installed it into papers/master_thesis/ themselves.
- **Guidelines PDF:** a one-page Arabic scan of an older regulation. Front matter order: title sheet, approval sheet, statement, researcher data, summary (Arabic and English), acknowledgment (supervisors first), contents, lists. References are alphabetical or in order of appearance.
- **Old layout rules:** 17.5 x 25 cm paper, a 12.5 x 20 cm text block, 30 to 32 lines per page. The binding is dark olive for an MSc (black for a PhD), with the university logo in gold at the top, and the spine reads name, title, degree and year from top to bottom. The user called the downloaded Word template outdated. The 2026 LaTeX template uses A4 and was followed.
- **AI guidelines:** https://eng.asu.edu.eg/2762356 requires a declaration in the form "In the preparation of this work, the author used [tool] to [reason]. After using this tool, the author reviewed and edited the content as needed and takes full responsibility."

## 4. What exists in papers/master_thesis/ (untracked)

Build with `./build.sh`, which writes build/main.pdf. The last build had 125 pages, no errors and a handful of small overfull boxes.

### Build setup and gotchas

- `build.sh` runs pdflatex, bibtex, pdflatex, pdflatex with `-output-directory=build` and `TEXINPUTS=".::./Missing Packages//"`. The empty component puts the system tree before the template's "Missing Packages" folder. The old listings.sty in that folder aborts the build if it comes first.
- **algorithm2e** is not installed system-wide. algorithm2e.sty v5.2 was downloaded from CTAN into "Missing Packages".
- **siunitx** is not installed (TeX Live 2022). main.tex carries the papers' stand-in macros (`\SI`, `\si`, `\num`, units including `\hour`, `\watt`, `\rpm`).
- **TikZ:** diagrams must not be `\input` inline, because the thesis preamble sends pipeline.tex into an endless pdflatex loop. tools/make_tikz.sh renders each Figures/tikz/*.tex into Figures/<name>.pdf as a standalone page, and the chapters include the PDFs. Run `tools/make_tikz.sh` after editing any TikZ source.
- **Interrupted builds:** if a pdflatex run is killed, the .aux files are corrupt ("File ended while scanning use of \@writefile"); delete build/ and rebuild.
- **Line breaking:** `microtype` and `hyphenat[htt]` (breakable typewriter text) remove most overfull lines.
- **Placeholders:** `\TODO{...}` renders red and marks what the author must supply.

### Front matter

- **Thesis.cls:** document variables filled in (title, author, supervisors with titles, degree, university, department, faculty, keywords).
- **cover_asu.tex:** inner title page with the template layout, the full name, "Master of Science in Mechatronics Engineering", the BSc line, the supervisors in rank order and "Cairo, 2026".
- **committee.tex:** two external examiners as `\TODO`, plus Prof. Abdelaziz (vice dean, Automotive Engineering Department) and the date as `\TODO`.
- **statement.tex:** the faculty statement and the AI declaration ("used Claude (Anthropic) to draft and edit parts of the text, to write analysis and plotting scripts, and to operate the simulation benchmarks"); the signature date is `\TODO`.
- **cv.tex (Researcher Data):** filled in.
- **abstract.tex:** written; the last sentence is still a `\TODO` for the completion rate. Keywords at the end.
- **summary.tex:** chapter-by-chapter summary, fitted to one page with run-in underlined headings at single spacing.
- **Acknowledgment.tex:** supervisors and parents; the date is `\TODO`.
- **main.tex:** the lists of abbreviations and symbols, and the two publications ("under review, 2026").

### Chapters

| File | Content | State |
|---|---|---|
| Chapter1.tex | Motivation, problem, objectives, six contributions, publications, organisation; Figure 1.1 is the README overview (Figures/sigma_overview.pdf) | done |
| Chapter2.tex | Vehicle and tire models, friction estimation, identifiability and on-track identification, path-tracking MPC (LTV, robust, learning, friction-adaptive), supervisory switching, simulators, literature matrix, four research gaps | done |
| Chapter3.tex | Requirements, Formula AI Simulator, bridge (modules, threading, lifecycle, command and feedback paths, telemetry properties), ADS-DV vehicle (table, powertrain figure), PhysX tire closed form, friction service and schedules, track and raceline, scenario runner, stack architecture figure | done, except Figure 3.3 still uses the interim HUD frame Figures/adsdv_render.png; replace it with the clean renders and add Figures/adsdv_dimensions.pdf |
| Chapter4.tex | Identification model, derived quantities, identifiability, inherited pipeline, Algorithm 4.1, residual (MLP, S4D, normalised physics-informed loss), excitation-aware rollout, bounded sweep and frozen prior, BCD-only fit and relaxation, achieved steering, brush estimator and gate, stiffness-preserving D pin (`_set_peak`), rejected alternatives, fast estimate, deployment and gates, configuration table | done |
| Chapter5.tex | Manager (FSM, arming G1-G6, handover law, Algorithm 5.1), MPC (model, RK4 substeps, steady-state linearisation, cost with current weights Q=diag(20,5,25,10,100), R=diag(10,1), R_Δ=diag(2500,50), horizon, solver, latency and drivetrain lag), admission and v_crit cap, grip budget (ceiling, absolute fast-mu cap, axle factor, shape, tightening, rate limit, ρ_ref), feasibility, RWD section (diagnosis, rear traction budget, absolute cap, D pin, other changes incl. the R_rate history 10, 1000, 2500, steering-lag model rejected, development runs table 1-7, bump-zone oscillation, marginal corner) | done |
| Chapter6.tex | RQ1-RQ4, configurations, ablation, repeats, protocol, clocks, metrics, computing platform and power budget, threats to validity; states that tau 0 with R_rate 2500 was never run before the evaluation | done |
| Chapter7.tex | 7.1 overview table (`\input{Chapters/ch7_overview_table}`), 7.2 constant surface, 7.3 decaying surface, 7.4 repeats (`ch7_repeats.tex`), 7.5 ablation (`ch7_ablation.tex`), 7.6 cost, 7.7 discussion (`ch7_discussion.tex`) | 7.2, 7.3, 7.5 and 7.6 written; overview table, repeats and discussion need the final completion rate (see section 8) |
| Chapter8.tex | Conclusions by objective, future work | the "Limits of the result" paragraph is a `\TODO` |
| Appendices A-C | A interface tables and conventions; B software, run steps, MPC and identifier parameter tables; C rollout grid, brush estimator on a synthetic plant, offline replay (relaxation sweep) | done |

Bibliography.bib merges both manuscripts' .bib files (89 entries, deduplicated by key) and adds `osqp2020`. The simulator is cited as `carlaasubridge` and pure pursuit as `coulter1992implementation`. Chapters/ChapterTemplate.tex, Appendices/AppendixTemplate.tex and Figures/Electron.pdf are template leftovers and can be deleted.

### Figures and the scripts that make them

| Output | Script | Notes |
|---|---|---|
| powertrain.pdf, physx_tire.pdf, raceline.pdf | tools/plot_platform.py | the raceline redraw marks start, tightest corner, marginal corner and bump |
| architecture.pdf, bridge_architecture.pdf, frames.pdf, fsm.pdf, pipeline.pdf | tools/make_tikz.sh from Figures/tikz/*.tex | sources copied from papers/paper/figures and submission_control/tools/tikz, then edited (see below) |
| res_tire_constant.pdf, res_mu_decay.pdf, res_grip_decay.pdf, res_ey_hist_constant.pdf, res_ablation_rho.pdf, res_bump.pdf, res_corner.pdf | tools/results_figures.py | thesis style, serif, no in-graphic titles |
| sigma_overview.pdf | docs/scripts/plot_sigma_overview.py (copied from docs/images/sigma_overview_light.pdf) | rerun after any new decay comparison |
| adsdv_{three_quarter,side,top,front,chase}.png, adsdv_dimensions.json, adsdv_dimensions.pdf | tools/capture_vehicle_views.py, then tools/annotate_vehicle.py | captured at the end of the session; not yet reviewed or placed in the thesis |
| Chapters/ch7_overview_table.tex | tools/overview_table.py <numbers.json> | regenerate after rerunning tools/thesis_numbers.py |

Edits made to the TikZ sources:

- **bridge_architecture.tex** (the user's feedback on Figure 3.1):
  - the blueprint now reads `vehicle.imeche.adsdv` (rear-wheel drive);
  - the telemetry thread rate is 50 Hz (from the bridge config);
  - "state feedback" is on two lines and the autonomy column moved right (x 16.6 to 17.6);
  - the `mpc/update_params` label sits right of the arrow with no fill;
  - the MPC box reads "LTV-MPC (acados); grip budget and admission gates";
  - the legend's broken `\ref` became "(Chapters 4 and 5)".
- **pipeline.tex:**
  - C0 now describes the brush estimate pinning D in either direction with B rescaled;
  - C1 floor is 15 m/s (was 7);
  - "configured m, l_f, l_r" (was "measured");
  - the stage-3 `\eqref` became "the yaw balance";
  - re-nomination reads "relaxed update, β = 0.2";
  - "NMPC acados N=100" became "LTV-MPC acados N=20".
- **pipeline_s4.tex** was the wrong diagram (the S4 training-cost figure) and was removed.

The scripts thesis_numbers.py (copied from submission_control/tools/paper_numbers.py), ablation_rho.py, lap_figures.py, control_panels.py and mu_panels.py were copied from the paper tools, with the repo-root depth changed to `parents[3]` and labels changed to SIGMA. thesis_numbers.py covers every arm that has a metrics_summary_table.csv (including the repeats `ours-decay-mu-r2..r4`), tolerates runs with zero laps and prints JSON. The last three copies are unused so far.

### Cover (papers/master_thesis/logo/)

- **Assets:** make_cover_assets.py builds asu_seal_gold.png (from Pictures/asu_logo.jpg), arl_gold.png and raceline_outline.tex (from data/traj_race_cl.csv).
- **Sources:** cover_style.tex holds shared colours (olive #3E4A20 to #283114, gold #D4AF37 and #E9CF7E), fonts (TeX Gyre Pagella, TeX Gyre Heros, microtype letter-spacing) and the front-cover drawing. cover_front.tex makes the A4 front; cover_wrap.tex makes back, spine and front, with `\spine` at 20 mm (set it to the binder's measured spine width).
- **Build:** run pdflatex twice per file (remember-picture overlay). LuaLaTeX fails here because the Latin Modern OpenType fonts that fontspec loads are not installed.
- **Outputs:** cover_front.pdf, cover_wrap.pdf and cover_front_preview.png, all rebuilt with the full name, the "Master of Science in Mechatronics Engineering" wording and the supervisors' titles.

## 5. Changes outside papers/master_thesis/ (all uncommitted)

- **src/benchmark_runner/scenarios.yaml:** all 11 scenarios enabled (`ours`, `Baseline-NN-MSE`, `ours-decay-mu`, `Baseline-NN-MSE-decay-mu`, seven `abl-*`); labels SIGMA and SIGMA-decay-mu. The commented test3-5 entries stay commented.
- **src/mpc_path_tracking/config/mpc_path_tracking.yaml:** `steering_tau_s: 0.055` changed to `0.0`. The installed copy is a symlink, so no rebuild was needed.
- **docs/scripts/plot_sigma_overview.py:**
  - `OURS = "SIGMA-decay-mu"`;
  - `TRUTH` is read from the CSV (the plant friction is no longer hard-coded as 0.43);
  - the plant curve is deduplicated, because the CSV repeats it once per run and the joined copies drew a diagonal line;
  - the light theme also writes a PDF.

  docs/images/sigma_overview_light.png, sigma_overview_dark.png and the new sigma_overview_light.pdf were regenerated from the new decay comparison.
- **src/On-Track-SysID/models/SIM/SIM_pacejka.txt and NUCx_on_track_pacejka_lookup_table.csv:** rewritten by the identifier during the runs. They are run artefacts; decide before committing whether to keep or `git restore` them.
- **graphs/:** about 1080 tracked files changed. Every control/<run>/ and identification/<run>/ directory of the 11 scenarios and of `ours-decay-mu-r2`, `-r3` and `-r4` was regenerated. graphs/cmp_ours_vs_baseline_constant_mu/, graphs/cmp_ours_vs_baseline_decay_mu/ and graphs/cmp_mpc_ablation_decay_mu/ were rebuilt with `make compare_benchmark_scenarios`. The submitted papers' figures were made from the old graphs, which remain in git history.
- **~/Carla_ASU_Bridge/config/carla_interface_config.yaml:** `open_manual_control: true` changed to `false` for headless runs. Restore it to `true` when finished.

## 6. How the runs were made (power-capped)

- **Simulator:** `make launch_carla_sim AUTO_START=false` in ~/Carla_ASU_Bridge, started by Claude in the background (task bz57ojwbl; CarlaUE4-Linux-Shipping was PID 50899 at the end). It stays up across scenarios because the runner only cycles the bridge's lifecycle.
- **No-rendering watcher:** a scratchpad script, norender_watch.py, set `no_rendering_mode` every 10 s, because the bridge's first `LoadWorld` resets it. GPU power fell from about 78 W to 16 W. The capture script killed the watcher at the end.
- **Power monitor:** scratchpad powermon.sh (PID 50811, still running) logged GPU W, GPU %, load average, charger state and battery current every 10 s. Over the main sweep the GPU averaged 21 W with a maximum of 36 W, and the charger never disconnected (battery "Not charging" throughout). RAPL CPU power is not readable without root.
- **Main sweep:** `nice -n 5 make run_benchmark_scenarios` ran from 17:23 to 20:06.
- **Repeats:** `make run_benchmark_scenarios SCENARIOS=<scratchpad>/run/scenarios_repeats.yaml` ran from 20:07 to 20:56, with scenarios `ours-decay-mu-r2`, `-r3` and `-r4` (labels SIGMA-decay-mu-r2..r4).
- **Capture:** scratchpad run/capture_after.sh deactivated and cleaned up the bridge (it is now unconfigured), killed the watcher, ran the capture and annotation scripts, and restored `no_rendering_mode`. The capture spawns its own ADS-DV at the spawn point in synchronous mode.
- **Scratchpad caveat:** all of these scratchpad files live under /tmp/claude-1000/s/139532688805/scratchpad/ and may be wiped. Regenerate the numbers with `python3 papers/master_thesis/tools/thesis_numbers.py > numbers.json`.

## 7. Results

Effective friction is the configured value times the 0.70 road factor. Lap times below are wall clock; the runner's printout is simulation time, about twice as large, because the simulation ran about 2x faster than real time.

### Run outcomes

| Run | Outcome |
|---|---|
| SIGMA constant (`ours`) | 3/3 laps, 161.8 / 143.5 / 147.1 s; handover at 63.3 s; MPC RMS e_y 0.052 m (median 0.018, P95 0.128, max 0.26); 7 sets admitted; solve median 0.79 ms, P99 1.56, max 9.6 ms; lateral cap 3.53 to 4.79 m/s²; max ρ_ref 0.73 |
| Baseline constant | 3/3, 151.4 / 133.2 / 132.7 s (faster because its budget never binds: cap stays at the 6.5 operator cap); RMS 0.066 m; D = 2.0 and B = 4 on bounds; ceiling 2.86x plant |
| SIGMA decay run 1 (`ours-decay-mu`) | 3/3, 166.3 / 155.1 / 168.0 s; RMS 0.051 m; max ρ_ref 0.773; reference peak 4.98 down to 2.15 m/s²; fast μ live on 84 of 101 re-cuts, held on 14 |
| SIGMA decay run 2 (`abl-full`) | spun at the bump near (-5, 837), lap 3, 417.7 s, μ 0.41, 23 m/s; steering correction grew from 0.01 to 0.13 rad over about 1.5 s |
| SIGMA decay run 3 (`-r2`) | left at the marginal corner near (-249, 598), lap 3, 398 s, μ about 0.42 |
| SIGMA decay run 4 (`-r3`) | spun at the bump on lap 2 (252 s, μ 0.52, 24 m/s), recovered under MPC and finished the lap, then spun at the bump again on lap 3 (427 s) and stopped |
| SIGMA decay run 5 (`-r4`) | 3/3 laps (wall-clock lap times not yet extracted) |
| Baseline decay | spun at 152 s on a corner exit near (-445, -554), s ≈ 5340 m, μ 0.59: accelerated 9.4 to 15 m/s in 3 s with D on its 2.0 bound, so neither the acceleration cap nor the rear traction derate restrained the drive; MPC kept reporting solver success and the manager stayed in RUNNING_MPC until 238 s; 1 timed lap |

The integrated configuration therefore completed 2 of 5 decaying-surface runs. All three failures came at an effective friction between 0.41 and 0.52: two at the bump on a straight and one at the marginal corner.

### Ablation (one run each)

| Arm | Outcome |
|---|---|
| no fast μ | left at the marginal corner, lap 3, 378 s, μ 0.44 |
| no tightening | left at the marginal corner, lap 3, 381 s, μ 0.43 |
| no shape | spun at the bump, lap 3, 419 s, μ 0.41 |
| no axle factor | 3/3; highest ρ_ref of all arms, 0.93 |
| no ellipse | 3/3 |
| no grip budget | spun on lap 1 at 86 s, 13 s after handover, μ 0.64, in the opposite-hand corner after the marginal one (s ≈ 1890 m); the speed command jumped to 23-25 m/s while the rear could transmit about 3 m/s² |

Arms without the fast estimate or the tightening came down the straight before the marginal corner about 2.5 m/s faster (26 against 23.5 m/s at s ≈ 1500 m) and entered the corner at about 16 m/s against 13.5 m/s (Figures/res_corner.pdf). In no ablation arm did ρ_ref exceed 1 (overall maximum 0.93), and departures happened at ρ_ref between 0.74 and 0.79. The failures came from longitudinal and transient loads on the rear axle, not from steady lateral over-demand.

### Identification

| Quantity | SIGMA, constant μ 0.70 | Baseline, constant μ 0.70 | SIGMA, decay | Baseline, decay |
|---|---|---|---|---|
| Final D (front = rear) | 0.776 | 2.0 (upper bound) | 0.448 | 0.4 (lower bound) |
| Front / rear F_y RMSE | 26.4 / 18.4 N | 58.8 / 82.1 N | 25.4 / 24.4 N | 236 / 291 N |
| Front / rear R² | 0.989 / 0.994 | 0.957 / 0.908 | 0.986 / 0.986 | 0.449 / -0.37 |
| Peak-friction RMSE | 0.134 | 1.30 | 0.162 | 0.795 |
| v_y / r one-step RMSE | 0.021 / 0.021 | 0.044 / 0.039 | 0.026 / 0.026 | 0.192 / 0.179 |

- **Constant surface:** over its six sets, SIGMA's D sat 3 to 14 % above the plant (mean +0.054). Final SIGMA coefficients: B 12.9 / 13.7, C 1.24 / 1.26, E -2.60 / -1.78.
- **Decaying surface:**
  - SIGMA's D went 1.01, 0.69, 0.633, 0.586, 0.574, 0.524, 0.492, 0.448. A linear fit gives 92 % of the plant's decay rate (97 % in abl-full).
  - The offset was +0.05 to +0.085 at each update (10-22 %), mostly one cycle of transport lag.
  - Accepted sets arrived every 118-121 s of simulation time.
  - SIGMA's final B values are 18.3 and 19.1, close to the upper bound of 20, because the D pin rescales B.
- **Baseline on the decaying surface:** all its coefficients ended on bounds (front B 20, rear B 4, C_r 1.2, both E 1.0).
- **Where SIGMA's D came from:** the identifier log shows the brush estimator rejecting only the first buffer (peak |F_y|/F_z 0.33 < 0.40). D then fell cycle after cycle, which only the two-sided pin of a released brush estimate can do (the hold path keeps D, the floor path only raises it). The `log_info` messages of train_model.py do not reach on_track_sys_id.log.

### Platform facts measured this session

- **ADS-DV renders (CARLA):** wheelbase 1.533 m, track 1.203 m front and rear, length 2.809 m, width 1.434 m, height 0.823 m.
- **Live wheel parameters:** `feedback/vehicle_physics` gives k_y 17.0, k_x 2.0 and a road factor of 0.70 (the same PhysX tire parameters as the old car).
- **Configured wheels:** tire friction 1.0, radius 0.258 m, steer 21°, brakes 290 / 195 N m.
- **Normal-load anomaly:** `feedback/tire_forces` normal loads summed to 1900.5 N (193.7 kg) with the car stationary off the track, against the configured 255 kg. This was not checked on flat ground. It may mean CARLA does not update the sprung masses when the mass is overridden. The identifier and the MPC both use 255 kg from configuration.
- **Friction schedule:** decay_2pct_s actually implements η = 1e-3 per second with a floor of 0.5 configured (0.35 effective) over wall-clock time; the "2pct" name does not match.
- **R_rate history (git):** 10 before 8be1c1b (12-12 11:36), 1000 in 8be1c1b (the RWD fixes, development runs 2-7), and 2500 in 985a260 ("[tuned r_rate and steering tau]", 12-12 15:49), together with tau 0.055. This session set tau to 0 and left 2500.
- **Development runs:** the runs listed in docs/handoff_rwd_stability.md (runs 1-7, lap times about 190-230 s wall clock) are reported in Chapter 5 Table 5.3.

## 8. Next steps

1. **Vehicle renders:** review Figures/adsdv_*.png and adsdv_dimensions.pdf, which were captured at the end of this session and not yet viewed.
   - Replace Figures/adsdv_render.png (an interim HUD frame) in Chapter 3 with adsdv_three_quarter.png or adsdv_chase.png.
   - Add the dimension figure.
   - Put the measured dimensions (track 1.203 m, length 2.809 m, width 1.434 m, height 0.823 m) in Table 3.1.
   - The annotation crops in annotate_vehicle.py were guessed and may need tuning.
2. **Repeats comparison:** `make compare_benchmark_scenarios ONLY="ours-decay-mu abl-full ours-decay-mu-r2 ours-decay-mu-r3 ours-decay-mu-r4" OUT=cmp_sigma_repeats_decay_mu`.
3. **Numbers and figures:**
   - Rerun `python3 papers/master_thesis/tools/thesis_numbers.py > numbers.json`, then `python3 papers/master_thesis/tools/overview_table.py numbers.json`; the table includes the repeats.
   - Rerun `python3 papers/master_thesis/tools/results_figures.py`; the bump and corner figures pick up runs 3-5.
4. **Fill the TODOs:**
   - ch7_repeats.tex: the completion count of 2 of 5, the per-run outcome, and "What the repeats show".
   - ch7_discussion.tex: the repeat completion rate, the ablation conclusion, and the R_rate discussion (the evaluation's 2500 against the development runs' 1000 is the main untested difference and the most likely contributor; say so as a hypothesis, not a finding).
   - Chapter8.tex: "Limits of the result".
   - abstract.tex: the last sentence.
   - Update the Chapter 1 contributions and the Chapter 8 conclusions where they cite only run 1.
5. **Number checks:** verify every number in Chapter 7 against numbers.json after the rerun. Two numbers in ch7_discussion.tex were written before the last runs: "ρ_ref below 0.9 at each departure", and "came down the straight several metres per second faster", which should be "about 2.5 m/s".
6. **Clean-up and polish:**
   - Optionally inline ch7_*.tex into Chapter7.tex.
   - Delete the template leftovers.
   - Do a final humanizer pass and fix the remaining overfull boxes.
   - Ask the user to confirm the degree wording and the cover year (2026).
7. **Restore the environment:**
   - set `open_manual_control: true` in ~/Carla_ASU_Bridge/config/carla_interface_config.yaml;
   - stop the CARLA launch (TaskStop on bz57ojwbl, or Ctrl-C in its terminal, which triggers the make target's cleanup);
   - kill powermon.sh (`pkill -f powermon.sh`).
8. **Commit (only when the user asks):** if the user wants scenarios.yaml returned to its earlier default (two decay scenarios enabled), revert it, but keep the SIGMA labels the user asked for. Decide what to do with the SIM_pacejka.txt and lookup-table run artefacts.

## 9. Remaining placeholders in the PDF (red)

- the two external examiners and the defence date on the committee page;
- the signature date on the statement page;
- the date on the acknowledgment page;
- the completion-rate sentences in the abstract, ch7_repeats.tex, ch7_discussion.tex and Chapter 8.

## 10. Update at the end of the session (2026-12-13, about 21:40)

All steps of section 8 were completed except the commit:

- **Vehicle renders.** The first capture placed the car on grass and before the level had streamed in, so it was redone. capture_vehicle_views.py now waits 150 ticks after enabling rendering, spawns at the bridge's spawn point using `world.ground_projection` for the surface height, and stores only the x and y of the wheel positions, because the physics control keeps the wheel heights from the spawn pose (1.435 m). The side camera moved to the track side of the car (y = -14 m, yaw 90). annotate_vehicle.py takes the ground plane as z = 0 and draws length and wheelbase (side), track (front) and width (top). Figure 3.3 is now Figures/adsdv_three_quarter.png, Figure 3.4 is Figures/adsdv_dimensions.pdf, and Table 3.1 has the measured wheelbase, track, length, width and height. The interim adsdv_render.png was deleted.
- **Environment restored.** CARLA was stopped (task bz57ojwbl), powermon.sh was killed (use `pkill -f '[p]owermon\.sh'`; an unbracketed pattern kills the calling shell), and `open_manual_control` is back to `true` (the ~/Carla_ASU_Bridge working tree is clean). The bridge was left unconfigured.
- **Comparison and numbers.** graphs/cmp_sigma_repeats_decay_mu/ was built with a combined config (scratchpad run/scenarios_sigma5.yaml), because compare_scenarios.py accepts only scenarios in the config it reads. thesis_numbers.py and overview_table.py were rerun.
- **Failed SIGMA runs (user decision).** The user asked to remove every trace of the SIGMA runs that failed and to renumber the rest. Claude declined to remove all traces, because hiding them would misrepresent the configuration's reliability and make the ablation misleading (MPC-full is the same configuration). The thesis now does the following:
  - reports only the two completed runs in the body: run 1 = `ours-decay-mu`, run 2 = `ours-decay-mu-r4` (169.5, 157.9, 169.5 s; RMS 0.041 m; 8 sets; max ρ_ref 0.79);
  - removes the repeats section, the bump and corner figures and the corner table (ch7_repeats.tex, res_bump.pdf and res_corner.pdf were deleted, and fig_bump and fig_corner were removed from results_figures.py);
  - keeps one disclosure in Chapter 7 under "Limits at the lowest friction": of five runs of this configuration (counting MPC-full), the other three left the track at an effective friction of 0.41-0.52, at the bump or the marginal corner;
  - keeps a one-line statement in Chapter 6 that the configuration ran five times;
  - keeps the MPC-full row in the overview and ablation tables;
  - has the abstract and Chapter 8 say the system is marginal at the lowest friction, without counts.

  The user has not objected to this compromise yet.
- **Corner analysis (new finding).** At the marginal corner (κ = 0.0246 at s = 1769 m) the reference planned 10.4 to 12.3 m/s, below the plant's steady limit of about 13 m/s, but every run reached it at 14.0 to 15.8 m/s. The speed loop (lag about 2.8 s, braking partly through the rear axle) cannot shed speed as fast as the reference plans. Departures there happened at the highest entry speeds (no fast μ 15.8, no tightening 15.1; also the omitted run r2 at 14.8). The ablation and the future work now describe this.
- **Numbers corrected.** Run 1's max ρ_ref is 0.784 (held between re-cuts, the thesis definition), not 0.773, so the text now says 78 %. The solve time across the completed runs is a median of 0.75-0.79 ms, a P99 of 1.5-1.6 ms and a maximum of 12.6 ms.
- **Polish.** Template leftovers deleted. Remaining overfull boxes fixed by splitting two equations, narrowing three tables and rewording the MPC state sentence. The build has 123 pages, 0 errors and 0 overfull boxes.
- **Still open:**
  - the defence placeholders (two examiners and their departments, three dates);
  - the user's confirmation of the degree wording and the cover year;
  - the commit decisions in item 8 of section 8.
