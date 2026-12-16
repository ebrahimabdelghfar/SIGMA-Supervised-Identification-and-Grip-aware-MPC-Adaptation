Revise and strengthen the Master's thesis in `@papers/master_thesis/` so that it fully addresses all examiner feedback and reads as a cohesive, well-defended engineering story.

**Strict Execution Order:** You MUST first resolve all examiner comments—including running any required simulations, new test cases, benchmarks, and technical revisions—**before generating or revising any graphs or figures**. Do not produce plots from outdated or incomplete runs; lock in all examiner-driven fixes and final experimental data first.

---

### Phase 1: Context, Examiner Resolution & Experiments (Complete First)
1. **Required Reading:**
   - Read all examiner reports in `@"/tmp/claude-1000/s/374523076216/scratchpad/"`.
   - Read `@docs/handoff_master_thesis.md` to understand current progress, architecture, and completed experiments before making changes.
2. **Resolve All Examiner Comments First:**
   - Systematically address every single critique, technical gap, and request raised by the examiners before moving on to figure generation.
   - You are authorized to rerun the simulator, design and run additional test cases, execute benchmarks, and extract fresh logs wherever needed to satisfy the examiners and substantiate every claim.
3. **Framing, Narrative & Structure:**
   - **Defend the work:** Never frame the thesis, its results, or its boundaries as failures. Present design choices, trade-offs, and limitations objectively and constructively as justified engineering decisions.
   - **Story-driven flow:** Ensure the manuscript progresses logically from problem motivation through methodology, experiments, and conclusions.
   - **Restructure Chapter 4:** Audit the subsection order in Chapter 4, which currently feels inconsistent and disjointed. Reorder and connect the subsections so the experimental narrative builds smoothly step by step.
4. **Academic Rigor & Citations:**
   - Cite the source (literature, datasheet, simulator config, or experimental log) for every numeric value, vehicle parameter, and assumption.
   - Explicitly state and justify every assumption made in modeling, identification, control, and evaluation.

---

### Phase 2: Figures, Graphs & Architecture Diagrams (Only After Phase 1 Is Complete)
Once all examiner comments are resolved and final simulation/benchmark logs are ready, audit every existing visual and generate all required new plots directly from the finalized data:

- **Mandatory revision of all existing graphs, figures, and architecture diagrams:**
  - Inspect and revise every existing plot, graph, figure, and architecture diagram across the entire thesis.
  - **Zero overlap:** Eliminate all overlapping text, labels, legends, tick marks, curves, boxes, and arrows.
  - **Visual clarity:** Adjust spacing, margins, font sizes, line weights, contrast, and alignment so every figure is crisp, uncluttered, and easy to read at print scale.
  - **Technical correctness:** Verify that every graph and figure is completely accurate—check plotted values against raw logs, verify axis labels, units, scales, legends, mathematical symbols, and arrow directions, and ensure every visual strictly matches its caption and the surrounding text.
- **Fix `@papers/master_thesis/Figures/pipeline.pdf`:**
  - Adjust layout and spacing so no text overlaps arrows.
  - Add the missing arrowhead/shape on the green box arrow so the diagram accurately matches the text description.
- **Add missing vehicle & performance figures:**
  - Vehicle friction circle (g-g diagram).
  - Vehicle Center of Gravity (CoG) location diagram and specifications.
  - Quasi-static driving style graph shape.
  - Track speed gradient plot achieved by $\sigma$ (showing speed distribution along the track).
  - Any additional plots needed to back up examiner-flagged claims.

---

### Phase 3: Humanizing, Cleanup & Final Verification
- **Use the `humanize` skill:** Run the `humanize` skill across all revised and newly written sections of the thesis so the prose reads naturally, directly, and like authentic human-authored academic engineering writing—removing AI-sounding phrasing, filler, and clichés while strictly preserving technical accuracy, citations, and LaTeX syntax.
- Remove all internal Claude notes and scratchpad artifacts from the thesis files, scripts, and logs.
- Confirm every examiner point is addressed with concrete evidence or explicit defense in the text.
- Visually inspect every existing, revised, and newly generated graph, figure, and architecture diagram to verify zero overlapping elements, full legibility, and 100% technical correctness (data, units, labels, and alignment with the text).
- Confirm the thesis compiles cleanly with zero errors or broken figure/citation references.