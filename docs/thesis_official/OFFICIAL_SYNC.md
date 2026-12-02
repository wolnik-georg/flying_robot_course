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
| 4.6 | section | Strategy 4: feedback linearisation with a flatness-preserving residual | ch4_control_architectures.tex:sec:ctrl-s4 | skeleton |
| 4.7 | section | What makes the comparison fair, and what it does not guarantee | ch4_control_architectures.tex:sec:ctrl-fairness | skeleton |
| 4.8 | section | Summary | ch4_control_architectures.tex:sec:ctrl-summary | skeleton |
| 5 | chapter | Experimental Setup and Protocol | ch5_experimental_setup.tex:ch:setup | skeleton |
| 5.1 | section | Platform | ch5_experimental_setup.tex:sec:setup-platform | skeleton |
| 5.2 | section | Flight volume | ch5_experimental_setup.tex:sec:setup-volume | skeleton |
| 5.3 | section | The formation library | ch5_experimental_setup.tex:sec:setup-scenarios | skeleton |
| 5.3.1 | subsection | The null scenarios | ch5_experimental_setup.tex:sec:setup-null | skeleton |
| 5.3.2 | subsection | Regimes, and why the library spans them | ch5_experimental_setup.tex: subsection "Regimes, and why the library spans them" | skeleton |
| 5.4 | section | Measurement and logging | ch5_experimental_setup.tex:sec:setup-logging | skeleton |
| 5.4.1 | subsection | Why the dataset is recorded onboard | ch5_experimental_setup.tex: subsection "Why the dataset is recorded onboard" | skeleton |
| 5.4.2 | subsection | What is recorded | ch5_experimental_setup.tex:sec:setup-recorded | skeleton |
| 5.4.3 | subsection | Time alignment across vehicles | ch5_experimental_setup.tex: subsection "Time alignment across vehicles" | skeleton |
| 5.5 | section | Gain tuning | ch5_experimental_setup.tex:sec:setup-tuning | skeleton |
| 5.5.1 | subsection | The method | ch5_experimental_setup.tex: paragraph "The method" | skeleton |
| 5.5.2 | subsection | The two objectives | ch5_experimental_setup.tex: paragraph "The two objectives" | skeleton |
| 5.5.3 | subsection | The fitted simulator parameters | ch5_experimental_setup.tex: paragraph "The fitted simulator parameters" | skeleton |
| 5.5.4 | subsection | The step limit | ch5_experimental_setup.tex: paragraph "The step limit" | skeleton |
| 5.5.5 | subsection | Tuning flights and tuned gains | ch5_experimental_setup.tex: paragraph "Tuning flights and tuned gains" | skeleton |
| 5.5.6 | subsection | The common simulator and its known limitation | ch5_experimental_setup.tex: paragraph "The simulator" + paragraph "A known limitation" | skeleton |
| 5.5.7 | subsection | From tuned to frozen | ch5_experimental_setup.tex: paragraph "From tuned to frozen" | skeleton |
| 5.6 | section | Protocol | ch5_experimental_setup.tex:sec:setup-protocol | skeleton |
| 5.6.1 | subsection | Hardware gate | ch5_experimental_setup.tex:sec:setup-gate | skeleton |
| 5.6.2 | subsection | Data collection | ch5_experimental_setup.tex:sec:setup-collect | skeleton |
| 5.6.3 | subsection | Comparison campaign | ch5_experimental_setup.tex:sec:setup-campaign | skeleton |
| 5.6.4 | subsection | Metrics | ch5_experimental_setup.tex:sec:setup-metrics | skeleton |
| 5.6.5 | subsection | Statistical treatment | ch5_experimental_setup.tex:sec:setup-stats | skeleton |
| 5.7 | section | The role of simulation | ch5_experimental_setup.tex:sec:setup-sim | skeleton |
| 5.8 | section | Threats to validity | ch5_experimental_setup.tex:sec:setup-validity | skeleton |
| 5.9 | section | Summary | ch5_experimental_setup.tex:sec:setup-summary | skeleton |
| 6 | chapter | Two-Robot Experimental Results | ch6_results_2robot.tex:ch:results2 | skeleton |
| 6.1 | section | Experimental campaign overview | ch6_results_2robot.tex:sec:res2-overview | skeleton |
| 6.2 | section | Tracking and attitude | ch6_results_2robot.tex:sec:res2-tracking | skeleton |
| 6.3 | section | Control effort and safety | ch6_results_2robot.tex:sec:res2-effort | skeleton |
| 6.4 | section | Predictive strategy (Strategy 2) | ch6_results_2robot.tex:sec:res2-nn | skeleton |
| 6.5 | section | Loop attribution | ch6_results_2robot.tex:sec:res2-attribution | skeleton |
| 6.6 | section | Hybrid strategy (Strategy 3) | ch6_results_2robot.tex:sec:res2-hybrid | skeleton |
| 6.7 | section | Feedback linearisation (Strategy 4) | new (not yet in the draft) | skeleton |
| 6.8 | section | Summary --- when which strategy | ch6_results_2robot.tex:sec:res2-summary | skeleton |
| 7 | chapter | Multi-Robot and Scaling Results | ch7_results_multirobot.tex:ch:results3 | skeleton |
| 7.1 | section | Three-robot comparison campaign | ch7_results_multirobot.tex:sec:res3-campaign | skeleton |
| 7.2 | section | Null scenarios and the measurement floor | ch7_results_multirobot.tex:sec:res3-null | skeleton |
| 7.3 | section | Transfer penalty for the summed predictor | ch7_results_multirobot.tex:sec:res3-transfer | skeleton |
| 7.4 | section | Extension to four and five vehicles | ch7_results_multirobot.tex:sec:res3-n4sketch | skeleton |
| 7.5 | section | Limitation if three-robot data are incomplete | ch7_results_multirobot.tex:sec:res3-limitation | skeleton |
| 7.6 | section | Chapter summary | ch7_results_multirobot.tex:sec:res3-summary | skeleton |
| 8 | chapter | Discussion | ch8_discussion.tex:ch:discussion | skeleton |
| 8.1 | section | RQ1 --- Reactive versus predictive compensation under identical conditions | ch8_discussion.tex:sec:disc-rq1 | skeleton |
| 8.2 | section | RQ2 --- Regime dependence | ch8_discussion.tex:sec:disc-rq2 | skeleton |
| 8.3 | section | RQ3 --- Two-robot training on three-robot formations | ch8_discussion.tex:sec:disc-rq3 | skeleton |
| 8.4 | section | RQ4 --- Cost versus performance | ch8_discussion.tex:sec:disc-rq4 | skeleton |
| 8.5 | section | Contributions revisited | ch8_discussion.tex:sec:disc-contrib | skeleton |
| 8.6 | section | Threats to validity, revisited | ch8_discussion.tex:sec:disc-validity | skeleton |
| 8.7 | section | The modelling assumptions, revisited | ch8_discussion.tex:sec:disc-assumptions | skeleton |
| 8.8 | section | The uncompensated moment residual | ch8_discussion.tex:sec:disc-moment | skeleton |
| 8.9 | section | Frozen gains and the scope of the comparison | ch8_discussion.tex:sec:disc-frozen | skeleton |
| 9 | chapter | Conclusion | ch9_conclusion.tex:ch:conclusion | skeleton |
| 9.1 | section | Summary | ch9_conclusion.tex:sec:conclusion-summary | skeleton |
| 9.2 | section | Answers to the research questions | ch9_conclusion.tex:sec:conclusion-rq | skeleton |
| 9.3 | section | Engineering takeaway | ch9_conclusion.tex:sec:conclusion-engineering | skeleton |
| 9.4 | section | Future work | ch9_conclusion.tex:sec:conclusion-future | skeleton |
| 9.5 | section | Closing remark | ch9_conclusion.tex:sec:conclusion-close | skeleton |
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
- **5.5.1 The method**: Promoted from a paragraph to a subsection: DiffCoTune is one of the focus topics, so its parts are visible in the table of contents.
- **5.5.2 The two objectives**: Promoted from a paragraph (same reason).
- **5.5.3 The fitted simulator parameters**: Promoted from a paragraph (same reason).
- **5.5.4 The step limit**: Promoted from a paragraph (same reason).
- **5.5.5 Tuning flights and tuned gains**: Promoted from a paragraph (same reason).
- **5.5.6 The common simulator and its known limitation**: Two draft paragraphs merged under one subsection; renamed to name the common simulator (same base for every controller).
- **5.5.7 From tuned to frozen**: Promoted from a paragraph (same reason).
- **6.7 Feedback linearisation (Strategy 4)**: NEW. The draft compares Strategies 0-4 in this chapter (ch6 introduction and campaign overview; Strategy 4 row in the summary table) but has no section for Strategy 4 while Strategies 2 and 3 have one. Proposal only: delete if Strategy 4 is to be reported inside the other sections.
- **A List of symbols**: Renamed from "List of symbols and abbreviations": the abbreviations get their own front-matter list ("List of abbreviations") next to the lists of figures and tables, as asked for the official version.
- **- Bibliography**: Empty heading; no references.bib copied yet.
- **Dropped:** none. Every chapter, section and subsection heading of the draft is kept, with its title unchanged.
- **Not included as headings:** the draft's other `\paragraph` headings (for example the per-strategy paragraphs "The law", "Reference", "Deviations" in Ch4); they stay paragraphs inside their sections.

## Proposals for the author (not applied)

- The thesis title and the chapter scope are unchanged from the draft. No change proposed.
- Ch6 "Feedback linearisation (Strategy 4)": keep as its own section, or report Strategy 4 inside the existing sections (tracking, effort, summary). Author decision.
- Declaration placement (before or after the title page) is still the open question of the draft's todo.
