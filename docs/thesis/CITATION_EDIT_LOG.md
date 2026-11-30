# Citation edit log

Rows are appended for every edited sentence that contains a `\cite` **or a number about prior work**,
after the `citation-audit-2026-08-27` baseline.

This log records **what changed and why**, not what the papers claim. Claims live in the `.tex`,
which is the source of truth. Do not copy claims here, and do not re-verify unchanged locked papers.

---

## Files whose SHA changed vs `CITATION_BASELINE.md`

| File | Status |
|---|---|
| `ch1_introduction.tex` | **changed** |
| `ch2_related_work.tex` | **changed** |
| `ch3_system_modelling.tex` | **changed** |
| `ch4_control_architectures.tex` | **changed** |
| `ch5_experimental_setup.tex` | **changed** |
| `docs/references.bib` | unchanged |
| `ch1`–`ch5_standalone.tex` | unchanged (wrappers) |

Regenerate with `sha256sum ch*.tex ../references.bib` once this pass is settled.

---

## Edits

| Date | File | Cite key | Old fragment | New fragment | Why |
|---|---|---|---|---|---|
| 2026-09-01 | ch1 | none | "For Strategies 0, 1, 2 and 4 it is" | "For Strategies 1, 2, 3 and 5 it is" | numbering |
| 2026-09-01 | ch1 | none | "does not extend to Strategies 3 and 6" | "does not extend to Strategies 4 and 6" | numbering |
| 2026-09-01 | ch2 | `zhang2024proxfly` | separation cell as one long line | same text wrapped with `\makecell` | clarity (overfull table) |
| 2026-09-01 | ch2 | `hsieh2026flatness` | separation cell as one long line | same text wrapped with `\makecell` | clarity (overfull table) |
| 2026-09-01 | ch2 | none | `\subsection{The superposition assumption}` | `\paragraph{...}`, label kept | structure (lone child) |
| 2026-09-01 | ch2 | none | `\subsection{Comparisons that do exist}` | `\paragraph{...}`, label kept | structure (lone child) |
| 2026-09-01 | ch2 | various | 15 clause-glue em-dashes | commas / sentence breaks | style (student comment) |
| 2026-09-01 | ch3 | none | "two controllers that compensate differently-defined residuals are not comparable" | families "are comparable as *controllers*… not required to compute the same internal quantity" | student comment: the old claim was wrong |
| 2026-09-01 | ch3 | `shi2020neuralswarm`, `hsieh2026flatness`, `kiran2025downwash`, `gielis2023aggregate` | force-scope sentence citing Kiran only | adds that Neural-Swarm compensates the vertical force, Hsieh's hardware FBL commands thrust and rates, and Kiran/Gielis measure force and moment **on a rig** | clarity: name the company the scoping decision keeps |
| 2026-09-01 | ch3 | `shi2020neuralswarm`, `shi2022neuralswarm2`, `cobobriesewitz2026lindi` | (new paragraph) | states family = deep sets from Neural-Swarm/NS2; widths and 987 params are **ours**; not Cobo's network; no spectral normalisation; ablation out of scope | student comment: architecture provenance was ambiguous |
| 2026-09-01 | ch3 | none | firmware path inline (overfull) | paths moved to a footnote | style (overfull line) |
| 2026-09-01 | ch4 | none | Strategy sections 0–7 | 1, 2, 3, 4, 5, 6, 7a, 7b + labels `sec:ctrl-s1..s7b` | numbering |
| 2026-09-01 | ch4 | none | Table 4.1 inside §4.9 | moved to chapter start, rows renumbered, 7a/7b split | structure: reader sees the set before the equations |
| 2026-09-01 | ch4 | none | "Every strategy is built on a geometric tracking controller on SE(3)" | "On *this* stack, Strategies 1, 2, 3 and 5 share a geometric substrate…" | student comment: was a claim about the literature |
| 2026-09-01 | ch4 | none | "representatives of their families, not reproductions" | core 1/2/3/5 follow families on one substrate, deviations listed, not bit-identical; optional 4/6/7 await author code | clarity |
| 2026-09-01 | ch4 | `zhang2024proxfly` | one section "Strategies 5 and 7" | split into 7a (cascaded, ProxFly) and 7b (geometric, ours), shared stance vs different inner loop | structure |
| 2026-09-01 | ch4 | `lee2010geometrictracking` | reduced-law paragraph | adds that restoring the feedforward bracket is a firmware change, outside this draft | clarity |
| 2026-09-01 | ch4 | none | eq. (4.6) began with `\dots` | full `a_des` line printed, last two terms labelled | student comment |
| 2026-09-01 | ch4 | none | "the intermediate ones are diagnostic" | adds that they are **not** additional strategies and will not be reported as Strategy 2 | clarity |
| 2026-09-01 | ch4 | `chee2024knodedwmpc`, `hsieh2025onlineadaptation`, `li2023ndpnmpc` | "computational cost may exclude it" | adds that nothing settles it: Chee and Hsieh run off-board, Li runs on a Jetson, not an STM32 | student comment: onboard feasibility stays open |
| 2026-09-01 | ch4 | none | "No training data." | "The method needs no training data; the residual is formed online from inertial and rotor-speed measurements." | style (stub) |
| 2026-09-01 | ch5 | none | Strategy numbers 0/1/2/3/4/6 | 1/2/3/4/5/6 | numbering |
| 2026-09-01 | ch5 | none | metrics: position RMSE only | adds attitude error $e_R$ (RMSE and peak), **and states the signal is not yet logged** and will be added before the campaign | student comment |
| 2026-09-01 | ch5 | none | "A1 and C1--C3 are static" | names them at first mention | clarity |
| 2026-09-01 | ch1–ch5 | none | 77 clause-glue em-dashes | commas / sentence breaks | style |

---

## Not changed in this pass

Locked citation numbers and experiment-identity facts are untouched: Neural-Swarm 2.4/9.4 and the
training-set split; NS2 16 @ 24 cm vs body ~1.5× vs abstract 3×; Smith 36 % = 3D; Chee off-board;
Hsieh 2025 hardware-only and off-board; Hsieh 2026 31 % abstract-only; Cobo 40 % no-payload;
ProxFly cascaded and off-board; Lee's full $M$ vs our reduced $\tau$; Kiran = rig; Bauersfeld
scale = $l$. The bibliography is unchanged. Tal's optical encoders and Smeur's motor-speed
measurement remain separate.

---

## Consistency pass, 2026-09-01 (second)

| Date | File | Cite key | Old fragment | New fragment | Why |
|---|---|---|---|---|---|
| 2026-09-01 | ch1 | `bauersfeld2024airflow` | "part of the problem , the mean flow" | "part of the problem: the mean flow" | punctuation scar left by em-dash removal; no claim changed |
| 2026-09-01 | ch4 | none | "strategies 1, 2 and 4 share the entire control loop" | "Strategies 2, 3 and 5 share the entire control loop" | **renumber bug** — the sentence is about INDI / geo+NN / hybrid |
| 2026-09-01 | ch1 | none | "defines the residual wrench that every strategy estimates" | "defines the residual this stack measures and logs… Strategy 7 does not form it" | leftover of the removed same-quantity claim |
| 2026-09-01 | ch3 | none | "is the single quantity every strategy in this thesis estimates" | "is what this stack measures and logs. Strategies 2, 3 and 5 consume it. Strategy 7 never forms it…" | same leftover |
| 2026-09-01 | ch4 | none | "Role. Not one of the seven, but flown as a condition…" | "Strategy 1 is the uncompensated baseline of Table 4.1. It is flown in every scenario so that…" | Strategy 1 is in the table, not outside the set |
| 2026-09-01 | ch1–ch5 | none | "the seven strategies" (5 places) | "Strategies 1–6 plus 7a and 7b (eight controllers; seven families, with residual RL split by inner loop)" | seven-vs-eight consistency |
| 2026-09-01 | ch4 | none | "Finally, each implementation is a representative of its family and not a reproduction…" | deleted | duplicated the new families-on-one-substrate paragraph |
| 2026-09-01 | ch1 | none | "the two- and multi-robot results chapters report… the discussion chapter…" | sentence-initial capitals | typography |
| 2026-09-01 | ch4 | none | "All of them track… through the same attitude allocation." | "The fair set, Strategies 1, 2, 3 and 5, tracks… Strategies 4, 6 and 7 do not share that allocator." | the claim was too broad after the renumber |

---

## 2026-09-09 Related-Work polish

- ch2 60 cm sentence aligned with locked Shi wording (matches ch1's "planners have adopted
  conservative separations, Shi et al. cite 60 cm from earlier planning work as one such example"
  clause; did not restore "commonly flown").
- Table 2.1 rows added, all facts drawn from prose already in §2.3–§2.5 (no new numbers, no new
  sources): Tal and Karaman~\cite{tal2018indi}, Smeur et al.~\cite{smeur2017cascadedindi},
  Yang et al.~\cite{yang2025flatnessresiduals}, Chee et al.~\cite{chee2024knodedwmpc},
  Li et al.~\cite{li2023ndpnmpc}, Shankar et al.~\cite{shankar2023docking}. Rows inserted in the
  chapter's own discussion order (reactive family first, then the predictive/injection
  subsections in the order they appear); Bauersfeld and Kiran deliberately excluded (they are
  characterisation, not closed-loop compensation).
- No locked number changed (NS 2.4/2.7/9.4 cm, NS2 16 vs 3×, Smith 36% = 3D, Cobo 40%
  no-payload, Hsieh 31% abstract-only / body 24%+29%, 20× is simulation, off-board qualifiers).
  No residual sign, Strategy 5 form, or fairness set (1/2/3/5) touched. No paper added to
  `references.bib`.
- `CITATION_BASELINE.md`'s `sha256sum` for `ch2_related_work.tex` will now differ from the
  27 Aug 2026 baseline table. This is an allowed post-baseline wording/table fix under an
  already-audited source set, not a new literature sweep — the baseline table is **not**
  retagged or regenerated in this pass.
- Build verified clean: `latexmk -pdf ch2_standalone.tex` compiles with no new errors and no
  overfull boxes (the only warnings are pre-existing cross-chapter refs that resolve only in
  the full thesis build).

| 2026-09-20 | ch1 | — | — | — | Ch.1 proofread — wording only; no number changed. |
| 2026-09-20 | ch1 | — | — | — | Ch.1 two list/splice fixes; no numbers. |
| 2026-09-22 | ch1 | — | — | — | Ch.1 contributions wording; fairness no longer “same gains for every family”. |
| 2026-09-22 | ch4, ch5 | — | — | — | Ch.4/5 fairness = per-strategy tune then freeze. |
| 2026-09-22 | ch1, ch2, ch4, ch5 | — | — | — | Removed campaign hybrid / NA-INDI (Strategy 4). Cobo remains literature only. Compared set 0–3. |
| 2026-09-22 | docs/07, 13, kick-off, C0, 05, 34, reserve | — | — | — | Planning docs: campaign hybrid removed; set 0–3; per-strategy tune-then-freeze. |
| 2026-09-27 | ch2 | — | — | — | Ch.2: shared-gain wording → per-strategy freeze; first gap does not promise a hybrid campaign cell. |
| 2026-09-27 | ch1–ch5 | — | — | — | Style pass ch1–ch5; ch3 Strategy 4 leftover → 1–2 (+ Strategy 0 logs); no claim numbers changed. |
| 2026-11-09 | ch2 §2.9 (new) | vonprittwitz2024diffquad | p. 1–2, Alg. 1, Tables I–II | new | "inefficient and expert-dependent"; slice doubling on plateau; gains ≥ 1e-8; gradients clipped to 10 %; start all 1; Table II: figure-8 better, position worse on all three test trajectories; z not excited; 3-page note, simulation only. Round 4. |
| 2026-11-09 | ch2 §2.9 (new) | cheng2024difftune | eq. 3, abstract, Sec. IV, VI, VII, App. C, Tables V–VI | new | Feasible set for stability; sensitivity propagation on measured states; L1; 0.63 kg quadrotor, ten trials, 3.5× vs initial gains; sim-only gains crashed on the two faster circles; actuation limits do not meet the differentiability requirement. Round 4. |
| 2026-11-09 | ch2 §2.9 (new) | krishna2025diffcotune | p. 2, Alg. 1–3, Sec. V-B, Figs. 6–7 | new | Alternating simulator fit / controller tuning per rollout; a few real rollouts; beats fixed mismatched model and sysId-then-tune; cart-pole and legged robots; single runs; preprint. Round 4. |
| 2026-11-09 | ch2 §2.9 (new), ch5 §5.5 | stenger2026bo | Sec. 2–3, 4.2, 6.3, 8.1–8.4, p. 22 | new | Black box, GP + acquisition; "typically fewer than ten interpretable parameters"; fixed crash penalty a simple heuristic; seeds, no leakage, median + IQR; suggests Friedman → Wilcoxon + Holm; "can be used to fairly compare different controller structures"; not to overfit the simulator. Round 4. |
| 2026-11-09 | ch4 §4.6 (S4 Training data, Deviations) | hsieh2026flatness | Sec. 4 eq. 23, Sec. 5.2 | new | KNODE training on integrated predictions; base station sends thrust + angular-velocity commands over the radio; force residual only with onboard PID; 4-neuron network trained on unaugmented FBL flights; 36 g Crazyflie 2.1 with thrust upgrade. Round 4. |
| 2026-11-09 | ch2 Gu paragraph | gu2025comparative | Sec. 1, 5.1 | reworded | Tuning for fairness by Bayesian optimisation; this thesis: switch keeps gains inside one controller, one automatic tuning procedure between structures. Round 4. |
| 2026-11-09 | ch1, ch2, ch4, ch5, ch6, ch8, ch9 | — | — | — | Round 4: Strategy 4 (FBL) implemented (Ch4 law, training data, deviations); fairness = learned-model switch keeps gains + one automatic tuning procedure; new Ch2 §2.9 and Ch5 §5.5; tier 1 = 60 cells (CONFIRM). Log: docs/thesis_revision/round4/round4_change_log.md. |
| 2026-11-30 | ch2 §2.9 last ¶, ch5 §5.5 (rewritten) | krishna2025diffcotune, cheng2024difftune, vonprittwitz2024diffquad, stenger2026bo | Krishna Alg. 1–3, Sec. V; Cheng Sec. VI-A (loss, θ ∈ [0.9θ, 1.1θ]); von Prittwitz p. 2; Stenger Sec. 8 | reworded / new | Round 5: tuning = DiffCoTune Split-Alternate with real flights; DiffTune cost (pos + Ψ) and 10 % trust region; von Prittwitz 10 % gradient clip; no leakage from test flights. Method only, no results. |
| 2026-11-30 | ch2 §2.6, Table 2.1, footnote ‡ | cobobriesewitz2026lindi, zhang2024proxfly, hsieh2026flatness | Cobo Fig. 6 means; ProxFly Sec. III-B2; Hsieh Sec. 5.1, Tables 1–2 | reworded | 19–24 % marked as computed from reported means; ProxFly docking: descent to 10 cm, release within 5 cm horizontally; Hsieh sim tracking sweep 0.2–0.6 m. |
| 2026-11-30 | ch1 §1.4, ch4 §4.6 | hsieh2026flatness, chee2024knodedwmpc, bauersfeld2024airflow | Hsieh Sec. 4, Sec. 5.2 | new | Strategy 4 in the paper's three hardware variants (Nominal-, ROM-, Learned-FBL); ROM = Chee's pairwise downwash model with Bauersfeld's jet airflow. |
| 2026-11-30 | ch4 §4.2 Deviations | foerster2015crazyflie (new) | eq. (2.18), mass table | new | V10 closed: controller inertia = diagonal of I_CF,2 (16.57 / 16.66 / 29.26 e-6 kg m²) of a 28 g Crazyflie 2.0; products of inertia neglected. PDF from ETH Research Collection (open access). |
| 2026-11-30 | ch2 §2.1, ch4 §4.2 (comments only) | lee2010geometrictracking | arXiv:1003.2005v1 Props. 2–3 | checked | V1 closed: 90°/180° regions confirmed in the CDC-titled preprint (v1, 10 Mar 2010); bib note changed from an internal note to "Preprint: arXiv:1003.2005v1"; v4 companion note likewise. Published IEEE version not held. |
| 2026-11-30 | ch5 §5.1, §5.3 | preiss2017crazyswarm (new), cobobriesewitz2026lindi | Preiss Secs. II, IV, VI; Cobo Sec. 5.1 | new | Poses broadcast and fused with the IMU in an onboard EKF; trajectories as piecewise polynomials sent to and evaluated on the vehicle; Crazyswarm2 builds on Crazyswarm with ROS 2. |
| 2026-11-30 | ch2 §2.1 | mellinger2011minsnap (new) | Mellinger & Kumar Secs. III–IV | new | Quadrotor differentially flat with four flat outputs; minimum-snap planning because the inputs relate algebraically to snap. |
| 2026-11-30 | ch5 §5.1 | mueller2015uwb (new) | Mueller et al. (reprint, ETH PhD 2016, P6), estimator section; firmware kalman_core.c header | new | Onboard EKF of the flight software is based on this filter; attitude kept as reference attitude plus three-component error. |
