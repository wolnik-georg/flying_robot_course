# Official thesis version: sync table

The official version (`docs/thesis_official/`) is the one shared with the supervisor. It starts as a skeleton (headings only) and catches up with the unofficial draft (`docs/thesis/`) step by step, by author decision per heading.

**How to move content:** copy the body of the source section from `docs/thesis/<file>` into the matching file here, below the heading; remove internal comments, todos and placeholders that should not reach the supervisor; set the state below to `content moved on <date>`. Figures, tables and citations need their files (fig_*.tex, a copy of references.bib) copied into this folder too: the official version never `\input`s from `docs/thesis/`.

Each heading in the .tex files carries a comment `% SOURCE: <file>:<label or heading>` pointing to the draft.

| No. | Level | Heading | Source in the unofficial draft (`docs/thesis/`) | State |
|---|---|---|---|---|
| - | front | Title page | titlepage.tex (title page) | skeleton |
| - | front | Eigenständigkeitserklärung | titlepage.tex (declaration, verbatim TU Berlin text) | skeleton |
| - | front | Use of generative AI tools | titlepage.tex (AI-tool table) | skeleton |
| - | front | Abstract | abstract.tex | skeleton |
| - | front | Contents | thesis_draft.tex (\tableofcontents) | skeleton |
| - | front | List of figures | new (not yet in the draft) | skeleton |
| - | front | List of tables | new (not yet in the draft) | skeleton |
| - | front | List of abbreviations | appendix_symbols.tex (abbreviations table) | skeleton |
| 1 | chapter | Introduction | ch1_introduction.tex:ch:intro | skeleton |
| 1.1 | section | Motivation | ch1_introduction.tex:sec:intro-motivation | skeleton |
| 1.2 | section | Problem | ch1_introduction.tex:sec:intro-problem | skeleton |
| 1.3 | section | Gap | ch1_introduction.tex:sec:intro-gap | skeleton |
| 1.4 | section | The compared strategies | ch1_introduction.tex:sec:intro-strategies | skeleton |
| 1.5 | section | Research questions | ch1_introduction.tex:sec:intro-rq | skeleton |
| 1.6 | section | Contributions | ch1_introduction.tex:sec:intro-contrib | skeleton |
| 1.7 | section | Scope | ch1_introduction.tex:sec:intro-scope | skeleton |
| 1.8 | section | Outline | ch1_introduction.tex:sec:intro-outline | skeleton |
| 2 | chapter | Background and Related Work | ch2_related_work.tex:ch:related | skeleton |
| 2.1 | section | Multirotor dynamics and baseline control | ch2_related_work.tex:sec:rw-baseline | skeleton |
| 2.2 | section | Aerodynamic interaction in multirotor teams | ch2_related_work.tex:sec:rw-physics | skeleton |
| 2.3 | section | Reactive compensation: measuring the residual online | ch2_related_work.tex:sec:rw-reactive | skeleton |
| 2.4 | section | Predictive compensation: learning the residual from relative state | ch2_related_work.tex:sec:rw-predictive | skeleton |
| 2.4.1 | subsection | The superposition assumption | ch2_related_work.tex:sec:rw-superposition (a labelled paragraph in the draft) | skeleton |
| 2.5 | section | Injecting the prediction: the controller matters | ch2_related_work.tex:sec:rw-inject | skeleton |
| 2.6 | section | Learning the compensation directly | ch2_related_work.tex:sec:rw-rl | skeleton |
| 2.7 | section | Hybrid reactive and predictive compensation | ch2_related_work.tex:sec:rw-hybrid | skeleton |
| 2.8 | section | How these methods are evaluated | ch2_related_work.tex:sec:rw-eval | skeleton |
| 2.8.1 | subsection | Comparisons that do exist | ch2_related_work.tex:sec:rw-existing-comparisons (a labelled paragraph in the draft) | skeleton |
| 2.9 | section | Automatic controller tuning | ch2_related_work.tex:sec:rw-tuning | skeleton |
| 2.10 | section | Summary and gap | ch2_related_work.tex:sec:rw-gap | skeleton |
| 3 | chapter | System Modelling and Residual-Force Formulation | ch3_system_modelling.tex:ch:model | skeleton |
| 3.1 | section | Notation and conventions | ch3_system_modelling.tex:sec:model-notation | skeleton |
| 3.2 | section | Rigid-body model with a residual wrench | ch3_system_modelling.tex:sec:model-dynamics | skeleton |
| 3.3 | section | Measuring the residual | ch3_system_modelling.tex:sec:model-measure | skeleton |
| 3.3.1 | subsection | What this measurement requires, and how it fails | ch3_system_modelling.tex:sec:model-measure-fail | skeleton |
| 3.3.2 | subsection | Sign convention in the control law | ch3_system_modelling.tex:sec:model-sign | skeleton |
| 3.4 | section | Predicting the residual from relative state | ch3_system_modelling.tex:sec:model-deepsets | skeleton |
| 3.4.1 | subsection | Deep-sets parameterisation | ch3_system_modelling.tex: subsection "Deep-sets parameterisation" | skeleton |
| 3.4.2 | subsection | The superposition assumption | ch3_system_modelling.tex:sec:model-superposition | skeleton |
| 3.4.3 | subsection | Input conditioning | ch3_system_modelling.tex:sec:model-guards | skeleton |
| 3.4.4 | subsection | Normalisation | ch3_system_modelling.tex: subsection "Normalisation" | skeleton |
| 3.5 | section | Assumptions and where they fail | ch3_system_modelling.tex:sec:model-assumptions | skeleton |
| 3.6 | section | Summary | ch3_system_modelling.tex:sec:model-summary | skeleton |
| 4 | chapter | Control Architectures | ch4_control_architectures.tex:ch:control | skeleton |
| 4.1 | section | The common controller | ch4_control_architectures.tex:sec:ctrl-common | skeleton |
| 4.1.1 | subsection | Position loop | ch4_control_architectures.tex: subsection "Position loop" | skeleton |
| 4.1.2 | subsection | Attitude loop | ch4_control_architectures.tex: subsection "Attitude loop" | skeleton |
| 4.1.3 | subsection | Parameters | ch4_control_architectures.tex: subsection "Parameters" | skeleton |
| 4.1.4 | subsection | Rates | ch4_control_architectures.tex: subsection "Rates" | skeleton |
| 4.1.5 | subsection | Runtime selection | ch4_control_architectures.tex:sec:ctrl-runtime | skeleton |
| 4.2 | section | Strategy 0: uncompensated geometric baseline | ch4_control_architectures.tex:sec:ctrl-s0 | skeleton |
| 4.3 | section | Strategy 1: INDI | ch4_control_architectures.tex:sec:ctrl-s1 | skeleton |
| 4.4 | section | Strategy 2: geometric with a learned residual | ch4_control_architectures.tex:sec:ctrl-s2 | skeleton |
| 4.5 | section | Strategy 3: INDI with a learned residual | ch4_control_architectures.tex:sec:ctrl-s3 | skeleton |
| 4.6 | section | Strategy 4: feedback linearisation (FBL) with flatness-preserving residual learning | ch4_control_architectures.tex:sec:ctrl-s4 | skeleton |
| 4.7 | section | What makes the comparison fair, and what it does not guarantee | ch4_control_architectures.tex:sec:ctrl-fairness | skeleton |
| 4.8 | section | Summary | ch4_control_architectures.tex:sec:ctrl-summary | skeleton |
| 5 | chapter | Gain Tuning with a Common Simulator | new chapter (draft: ch5_experimental_setup.tex:sec:setup-tuning + appendix_simulator.tex) | skeleton |
| 5.1 | section | Why automatic tuning | ch5_experimental_setup.tex:sec:setup-tuning (opening paragraph); ch2_related_work.tex:sec:rw-tuning | skeleton |
| 5.2 | section | The tuning method (DiffCoTune) | ch5_experimental_setup.tex: paragraph "The method"; AUDIT/10_method_for_thesis.md (frc_desk_audit), "What is the same" | skeleton |
| 5.3 | section | Differences from the original method | new (not yet in the draft); AUDIT/10_method_for_thesis.md (frc_desk_audit), deviations 1-11 | skeleton |
| 5.4 | section | The common simulator | ch5_experimental_setup.tex: paragraph "The simulator" + paragraph "A known limitation"; appendix_simulator.tex; FREEZE_PACKAGE_KD.json (frc_desk_audit, desk_s1_gap) (simulator_frsim, checks, known_limits) | skeleton |
| 5.5 | section | Objectives and the per-round simulator fit | ch5_experimental_setup.tex: paragraph "The two objectives" + paragraph "The fitted simulator parameters"; AUDIT/10_method_for_thesis.md (frc_desk_audit), deviation 1 (rule RF) | skeleton |
| 5.6 | section | Step limit and safety rules | ch5_experimental_setup.tex: paragraph "The step limit" + step Check of paragraph "The method"; AUDIT/10_method_for_thesis.md (frc_desk_audit), deviations 2 and 9 | skeleton |
| 5.7 | section | Tuning flights and frozen gains | ch5_experimental_setup.tex: paragraph "Tuning flights and tuned gains" + paragraph "From tuned to frozen" | skeleton |
| 5.8 | section | Summary | new (not yet in the draft) | skeleton |
| 6 | chapter | Experimental Setup and Protocol | ch5_experimental_setup.tex:ch:setup | skeleton |
| 6.1 | section | Platform | ch5_experimental_setup.tex:sec:setup-platform | skeleton |
| 6.2 | section | Flight volume | ch5_experimental_setup.tex:sec:setup-volume | skeleton |
| 6.3 | section | The formation library | ch5_experimental_setup.tex:sec:setup-scenarios | skeleton |
| 6.3.1 | subsection | The null scenarios | ch5_experimental_setup.tex:sec:setup-null | skeleton |
| 6.3.2 | subsection | Regimes, and why the library spans them | ch5_experimental_setup.tex: subsection "Regimes, and why the library spans them" | skeleton |
| 6.4 | section | Measurement and logging | ch5_experimental_setup.tex:sec:setup-logging | skeleton |
| 6.4.1 | subsection | Why the dataset is recorded onboard | ch5_experimental_setup.tex: subsection "Why the dataset is recorded onboard" | skeleton |
| 6.4.2 | subsection | What is recorded | ch5_experimental_setup.tex:sec:setup-recorded | skeleton |
| 6.4.3 | subsection | Time alignment across vehicles | ch5_experimental_setup.tex: subsection "Time alignment across vehicles" | skeleton |
| 6.5 | section | Protocol | ch5_experimental_setup.tex:sec:setup-protocol | skeleton |
| 6.5.1 | subsection | Hardware gate | ch5_experimental_setup.tex:sec:setup-gate | skeleton |
| 6.5.2 | subsection | Data collection | ch5_experimental_setup.tex:sec:setup-collect | skeleton |
| 6.5.3 | subsection | Comparison campaign | ch5_experimental_setup.tex:sec:setup-campaign | skeleton |
| 6.5.4 | subsection | Metrics | ch5_experimental_setup.tex:sec:setup-metrics | skeleton |
| 6.5.5 | subsection | Statistical treatment | ch5_experimental_setup.tex:sec:setup-stats | skeleton |
| 6.6 | section | The role of simulation | ch5_experimental_setup.tex:sec:setup-sim | skeleton |
| 6.7 | section | Threats to validity | ch5_experimental_setup.tex:sec:setup-validity | skeleton |
| 6.8 | section | Summary | ch5_experimental_setup.tex:sec:setup-summary | skeleton |
| 7 | chapter | Two-Robot Experimental Results | ch6_results_2robot.tex:ch:results2 | skeleton |
| 7.1 | section | Experimental campaign overview | ch6_results_2robot.tex:sec:res2-overview | skeleton |
| 7.2 | section | Tracking and attitude | ch6_results_2robot.tex:sec:res2-tracking | skeleton |
| 7.3 | section | Control effort and safety | ch6_results_2robot.tex:sec:res2-effort | skeleton |
| 7.4 | section | Predictive strategy (Strategy 2) | ch6_results_2robot.tex:sec:res2-nn | skeleton |
| 7.5 | section | Hybrid strategy (Strategy 3) | ch6_results_2robot.tex:sec:res2-hybrid | skeleton |
| 7.6 | section | Feedback linearisation: Nominal-, ROM- and Learned-FBL (Strategy 4) | new (not yet in the draft) | skeleton |
| 7.7 | section | Summary --- when which strategy | ch6_results_2robot.tex:sec:res2-summary | skeleton |
| 8 | chapter | Three-Robot Results | ch7_results_multirobot.tex:ch:results3 | skeleton |
| 8.1 | section | Three-robot comparison campaign | ch7_results_multirobot.tex:sec:res3-campaign | skeleton |
| 8.2 | section | Null scenarios and the measurement floor | ch7_results_multirobot.tex:sec:res3-null | skeleton |
| 8.3 | section | Generalisation to unseen three-robot formations | ch7_results_multirobot.tex:sec:res3-transfer | skeleton |
| 8.4 | section | Chapter summary | ch7_results_multirobot.tex:sec:res3-summary | skeleton |
| 9 | chapter | Discussion | ch8_discussion.tex:ch:discussion | skeleton |
| 9.1 | section | RQ1 --- Reactive versus predictive compensation under identical conditions | ch8_discussion.tex:sec:disc-rq1 | skeleton |
| 9.2 | section | RQ2 --- Regime dependence | ch8_discussion.tex:sec:disc-rq2 | skeleton |
| 9.3 | section | RQ3 --- Two-robot training on three-robot formations | ch8_discussion.tex:sec:disc-rq3 | skeleton |
| 9.4 | section | RQ4 --- Cost versus performance | ch8_discussion.tex:sec:disc-rq4 | skeleton |
| 9.5 | section | Contributions revisited | ch8_discussion.tex:sec:disc-contrib | skeleton |
| 9.6 | section | Threats to validity, revisited | ch8_discussion.tex:sec:disc-validity | skeleton |
| 9.7 | section | The modelling assumptions, revisited | ch8_discussion.tex:sec:disc-assumptions | skeleton |
| 9.8 | section | The uncompensated moment residual | ch8_discussion.tex:sec:disc-moment | skeleton |
| 9.9 | section | Frozen gains and the scope of the comparison | ch8_discussion.tex:sec:disc-frozen | skeleton |
| 10 | chapter | Conclusion | ch9_conclusion.tex:ch:conclusion | skeleton |
| 10.1 | section | Summary | ch9_conclusion.tex:sec:conclusion-summary | skeleton |
| 10.2 | section | Answers to the research questions | ch9_conclusion.tex:sec:conclusion-rq | skeleton |
| 10.3 | section | Engineering takeaway | ch9_conclusion.tex:sec:conclusion-engineering | skeleton |
| 10.4 | section | Future work | ch9_conclusion.tex:sec:conclusion-future | skeleton |
| 10.5 | section | Closing remark | ch9_conclusion.tex:sec:conclusion-close | skeleton |
| A | chapter | List of symbols | appendix_symbols.tex:app:symbols | skeleton |
| B | chapter | Reproducibility and artefacts | appendix_artefacts.tex:app:artefacts | skeleton |
| C | chapter | The simulator used for tuning | appendix_simulator.tex:app:simulator | skeleton |
| - | back | Bibliography | thesis_draft.tex (\bibliography{../references}) | skeleton |

## Headings that differ from the unofficial draft

- **- Use of generative AI tools**: Heading only; the table stays in the draft until moved.
- **- List of figures**: NEW: the draft has no list of figures.
- **- List of tables**: NEW: the draft has no list of tables.
- **- List of abbreviations**: MOVED to the front matter from Appendix A.
- **2.4.1 The superposition assumption**: Promoted from a labelled paragraph to a subsection, so it appears in the table of contents; it is cross-referenced like a section.
- **2.8.1 Comparisons that do exist**: Promoted from a labelled paragraph to a subsection (same reason as above).
- **4.6 Strategy 4: feedback linearisation (FBL) with flatness-preserving residual learning**: RENAMED (official version, 2026-12-02): draft "Strategy 4: feedback linearisation with a flatness-preserving residual". Names as in Hsieh et al. 2026 (hsieh2026flatness.pdf, Sec. 3.3 and Sec. 5.2): 'feedback linearization (FBL) controller'; hardware variants Nominal-FBL, ROM-FBL, Learned-FBL (= draft Strategies 4a, 4b, 4c). British spelling 'linearisation' kept as in the rest of the thesis.
- **5 Gain Tuning with a Common Simulator**: NEW CHAPTER (decision 2026-12-02): auto-tuning gets its own chapter after Control Architectures; built from draft 5.5 (Gain tuning, removed from Experimental Setup) and Appendix C. Later chapters shift by one.
- **5.1 Why automatic tuning**: NEW CHAPTER (decision 2026-12-02); from the opening paragraph of draft 5.5.
- **5.2 The tuning method (DiffCoTune)**: From draft 5.5.1. SIMPLIFIED (official version only, 2026-12-02): "split-alternate" dropped from the heading.
- **5.3 Differences from the original method**: NEW: the draft has no deviation list; the audit lists eleven deviations from Krishna et al.
- **5.4 The common simulator**: SIMPLIFIED (official version only, 2026-12-02): one section without subsections; covers the two simulators (firmware and differentiable copy, audit deviation 11), the parameters and their sources, the validation against real flights and the known limitations. Details stay in Appendix C.
- **5.5 Objectives and the per-round simulator fit**: SIMPLIFIED (official version only, 2026-12-02): draft 5.5.2 and 5.5.3 merged. When moved: since rule RF (2026-12-02) only the downwash and plume strengths are refitted; the draft still lists thrust factor, motor time constant and rpm delay.
- **5.6 Step limit and safety rules**: From draft 5.5.4, extended by the safety rules (preview, R3/RS, RO).
- **5.7 Tuning flights and frozen gains**: SIMPLIFIED (official version only, 2026-12-02): draft 5.5.5 and 5.5.7 merged.
- **5.8 Summary**: NEW: chapter summary, as in the other chapters.
- **6 Experimental Setup and Protocol**: Renumbered 5 -> 6. Section 5.5 Gain tuning REMOVED (not replaced by a pointer heading: an empty one-line section would break the flow; the chapter order already puts tuning just before it).
- **7 Two-Robot Experimental Results**: Renumbered 6 -> 7. Section "Loop attribution" (draft sec:res2-attribution) REMOVED for now (decision 2026-12-02). Strategy 4 results section 7.6 restored with the paper's names.
- **7.6 Feedback linearisation: Nominal-, ROM- and Learned-FBL (Strategy 4)**: RESTORED (author, 2026-12-02): the draft compares Strategies 0-4 in this chapter but has no Strategy 4 section. Names as in Hsieh et al. 2026 (hsieh2026flatness.pdf, Sec. 3.3 and Sec. 5.2): 'feedback linearization (FBL) controller'; hardware variants Nominal-FBL, ROM-FBL, Learned-FBL (= draft Strategies 4a, 4b, 4c). British spelling 'linearisation' kept as in the rest of the thesis.
- **8 Three-Robot Results**: Renumbered 7 -> 8 and RENAMED from "Multi-Robot and Scaling Results" (vehicle scope: two, then three vehicles; decision 2026-12-02). Draft sections sec:res3-n4sketch and sec:res3-limitation REMOVED (out of scope). Draft section sec:res3-transfer kept as 8.3 under a simpler heading.
- **8.3 Generalisation to unseen three-robot formations**: RESTORED and RENAMED (official version, 2026-12-02): draft "Transfer penalty for the summed predictor". Same content (RQ3): how much the prediction error grows when the model trained only on two-robot flights is used on three-robot formations it has not seen in training.
- **9 Discussion**: Renumbered 8 -> 9.
- **10 Conclusion**: Renumbered 9 -> 10.
- **A List of symbols**: Renamed from "List of symbols and abbreviations": the abbreviations get their own front-matter list ("List of abbreviations") next to the lists of figures and tables, as asked for the official version.
- **- Bibliography**: Empty heading; no references.bib copied yet.
- **Removed (decision 2026-12-02):** draft 5.5 Gain tuning (moved into the new Chapter 5); draft 6.5 Loop attribution; draft sections sec:res3-n4sketch and sec:res3-limitation of the three-robot chapter (vehicle scope).
- **Renumbering:** new Chapter 5; old Chapters 5-9 are now 6-10; Chapter 7: Hybrid 7.5, Strategy 4 7.6, Summary 7.7; Chapter 8: four sections.
- **Vehicle scope check:** every heading of the official version was checked; none refers to more than three vehicles.
- **Not included as headings:** the draft's other `\paragraph` headings (for example "The law", "Reference", "Deviations" in the strategy sections); they stay paragraphs inside their sections.

## Notes for moving content into Chapter 5

- The common simulator (candidate KD) is a proposal awaiting the author's sign-off (freeze package of 2026-12-03); 5.4 states parameters only once it is frozen.
- 5.6: the draft's list of fitted parameters predates rule RF (2026-12-02); use the audit's method statement.
- Rules RF, RO and the flight voltage are adopted for S0-S3; for Strategy 4 the tuning branch does not yet have them (audit, 2026-12-02), so "identical procedure" holds for S0-S3 only until that is decided.

## Official-only simplifications (2026-12-02, not decisions for the draft)

- Chapter 5 without subsections (8 sections instead of 10 plus 4 subsections).
- Simpler headings: 8.3 "Generalisation to unseen three-robot formations" (draft: Transfer penalty for the summed predictor); 4.6 and 7.6 use the FBL names of Hsieh et al.
- These make the first version for the supervisor simpler; they may come back later.

## Decisions to apply later to the unofficial draft (not applied to docs/thesis/ yet)

1. Auto-tuning as its own chapter after Control Architectures, built from draft 5.5 and Appendix C; section 5.5 leaves Experimental Setup; Appendix C stays as the detailed simulator appendix.
2. Remove the results section Loop attribution (draft sec:res2-attribution) for now.
3. Vehicle scope two, then three vehicles: remove draft sections sec:res3-n4sketch and sec:res3-limitation, rename Chapter 7 to Three-Robot Results, and remove every mention of larger teams elsewhere in the draft (text, future work).

## Proposals for the author (not applied)

- The thesis title is unchanged from the draft. No change proposed.
- Declaration placement (before or after the title page) is still the open question of the draft's todo.
