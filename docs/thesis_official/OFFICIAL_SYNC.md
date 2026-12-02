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
| 1.3 | section | What is missing | ch1_introduction.tex:sec:intro-gap | skeleton |
| 1.4 | section | The compared strategies | ch1_introduction.tex:sec:intro-strategies | skeleton |
| 1.5 | section | Research questions | ch1_introduction.tex:sec:intro-rq | skeleton |
| 1.6 | section | Contributions | ch1_introduction.tex:sec:intro-contrib | skeleton |
| 1.7 | section | Scope | ch1_introduction.tex:sec:intro-scope | skeleton |
| 1.8 | section | Structure of the thesis | ch1_introduction.tex:sec:intro-outline | skeleton |
| 2 | chapter | Background and Related Work | ch2_related_work.tex:ch:related | skeleton |
| 2.1 | section | How a quadrotor moves and is controlled | ch2_related_work.tex:sec:rw-baseline | skeleton |
| 2.2 | section | How the airflow of one quadrotor affects another | ch2_related_work.tex:sec:rw-physics | skeleton |
| 2.3 | section | Measuring the disturbance during flight | ch2_related_work.tex:sec:rw-reactive | skeleton |
| 2.4 | section | Predicting the disturbance from the neighbours' positions | ch2_related_work.tex:sec:rw-predictive | skeleton |
| (in 2.4) | (left out) | Adding up the effect of each neighbour | ch2_related_work.tex:sec:rw-superposition (a labelled paragraph in the draft) | skeleton |
| 2.5 | section | How the prediction is used by the controller | ch2_related_work.tex:sec:rw-inject | skeleton |
| 2.6 | section | Learning the correction directly (reinforcement learning) | ch2_related_work.tex:sec:rw-rl | skeleton |
| 2.7 | section | Combining measurement and prediction | ch2_related_work.tex:sec:rw-hybrid | skeleton |
| 2.8 | section | How published methods are tested | ch2_related_work.tex:sec:rw-eval | skeleton |
| (in 2.8) | (left out) | Existing comparisons | ch2_related_work.tex:sec:rw-existing-comparisons (a labelled paragraph in the draft) | skeleton |
| 2.9 | section | Automatic tuning of controller gains | ch2_related_work.tex:sec:rw-tuning | skeleton |
| 2.10 | section | Summary and what is missing | ch2_related_work.tex:sec:rw-gap | skeleton |
| 3 | chapter | Quadrotor Model and Disturbance Force | ch3_system_modelling.tex:ch:model | skeleton |
| 3.1 | section | Notation | ch3_system_modelling.tex:sec:model-notation | skeleton |
| 3.2 | section | Quadrotor motion model with a disturbance term | ch3_system_modelling.tex:sec:model-dynamics | skeleton |
| 3.3 | section | Measuring the disturbance | ch3_system_modelling.tex:sec:model-measure | skeleton |
| (in 3.3) | (left out) | What the measurement needs and when it fails | ch3_system_modelling.tex:sec:model-measure-fail | skeleton |
| (in 3.3) | (left out) | Sign of the correction in the controller | ch3_system_modelling.tex:sec:model-sign | skeleton |
| 3.4 | section | Predicting the disturbance from the neighbours' positions | ch3_system_modelling.tex:sec:model-deepsets | skeleton |
| (in 3.4) | (left out) | The neural network (deep sets) | ch3_system_modelling.tex: subsection "Deep-sets parameterisation" | skeleton |
| (in 3.4) | (left out) | Adding up the effect of each neighbour | ch3_system_modelling.tex:sec:model-superposition | skeleton |
| (in 3.4) | (left out) | Which neighbours enter the network | ch3_system_modelling.tex:sec:model-guards | skeleton |
| (in 3.4) | (left out) | Scaling of the network inputs | ch3_system_modelling.tex: subsection "Normalisation" | skeleton |
| 3.5 | section | Assumptions and their limits | ch3_system_modelling.tex:sec:model-assumptions | skeleton |
| 3.6 | section | Summary | ch3_system_modelling.tex:sec:model-summary | skeleton |
| 4 | chapter | Strategies 0 to 3: Geometric Controller with Corrections | ch4_control_architectures.tex:ch:control (Strategies 0-3) | skeleton |
| 4.1 | section | Strategy 0: geometric controller without correction | ch4_control_architectures.tex:sec:ctrl-common + sec:ctrl-s0 | skeleton |
| (in 4.1) | (left out) | Position control | ch4_control_architectures.tex: subsection "Position loop" | skeleton |
| (in 4.1) | (left out) | Attitude control | ch4_control_architectures.tex: subsection "Attitude loop" | skeleton |
| (in 4.1) | (left out) | Gains and parameters | ch4_control_architectures.tex: subsection "Parameters" | skeleton |
| (in 4.1) | (left out) | Update rates | ch4_control_architectures.tex: subsection "Rates" | skeleton |
| (in 4.1) | (left out) | Choosing the strategy with on/off switches | ch4_control_architectures.tex:sec:ctrl-runtime | skeleton |
| 4.2 | section | Strategy 1: correcting with the measured disturbance (INDI) | ch4_control_architectures.tex:sec:ctrl-s1 | skeleton |
| 4.3 | section | Strategy 2: correcting with a predicted disturbance (neural network) | ch4_control_architectures.tex:sec:ctrl-s2 | skeleton |
| 4.4 | section | Strategy 3: measurement and prediction combined | ch4_control_architectures.tex:sec:ctrl-s3 | skeleton |
| 5 | chapter | Strategies 4 to 6: Feedback Linearisation (FBL) | ch4_control_architectures.tex:sec:ctrl-s4 | skeleton |
| 5.1 | section | Strategy 4: Nominal-FBL, without a disturbance model | ch4_control_architectures.tex:sec:ctrl-s4 (variant 4a) | skeleton |
| 5.2 | section | Strategy 5: ROM-FBL, with a physical downwash model | ch4_control_architectures.tex:sec:ctrl-s4 (variant 4b) | skeleton |
| 5.3 | section | Strategy 6: Learned-FBL, physical model plus neural network | ch4_control_architectures.tex:sec:ctrl-s4 (variant 4c) | skeleton |
| 5.4 | section | All seven strategies side by side | ch4_control_architectures.tex:sec:ctrl-summary + sec:ctrl-fairness | skeleton |
| 6 | chapter | Automatic Gain Tuning | new chapter (draft: ch5_experimental_setup.tex:sec:setup-tuning + appendix_simulator.tex) | skeleton |
| 6.1 | section | Why the gains are tuned automatically | ch5_experimental_setup.tex:sec:setup-tuning (opening paragraph); ch2_related_work.tex:sec:rw-tuning | skeleton |
| 6.2 | section | The tuning method (DiffCoTune) | ch5_experimental_setup.tex: paragraph "The method"; AUDIT/10_method_for_thesis.md (frc_desk_audit), "What is the same" | skeleton |
| 6.3 | section | Differences from the original method | new (not yet in the draft); AUDIT/10_method_for_thesis.md (frc_desk_audit), deviations 1-11 | skeleton |
| 6.4 | section | The simulator | ch5_experimental_setup.tex: paragraph "The simulator" + paragraph "A known limitation"; appendix_simulator.tex; FREEZE_PACKAGE_KD.json (frc_desk_audit, desk_s1_gap) (simulator_frsim, checks, known_limits) | skeleton |
| 6.5 | section | The two cost functions and the simulator fit | ch5_experimental_setup.tex: paragraph "The two objectives" + paragraph "The fitted simulator parameters"; AUDIT/10_method_for_thesis.md (frc_desk_audit), deviation 1 (rule RF) | skeleton |
| 6.6 | section | Step size limit and safety rules | ch5_experimental_setup.tex: paragraph "The step limit" + step Check of paragraph "The method"; AUDIT/10_method_for_thesis.md (frc_desk_audit), deviations 2 and 9 | skeleton |
| 6.7 | section | Tuning flights and final gains | ch5_experimental_setup.tex: paragraph "Tuning flights and tuned gains" + paragraph "From tuned to frozen" | skeleton |
| 6.8 | section | Summary | new (not yet in the draft) | skeleton |
| 7 | chapter | Experimental Setup and Procedure | ch5_experimental_setup.tex:ch:setup | skeleton |
| 7.1 | section | Quadrotors and hardware | ch5_experimental_setup.tex:sec:setup-platform | skeleton |
| 7.2 | section | Flight area | ch5_experimental_setup.tex:sec:setup-volume | skeleton |
| 7.3 | section | The flight scenarios | ch5_experimental_setup.tex:sec:setup-scenarios | skeleton |
| (in 7.3) | (left out) | Reference flights at the same height | ch5_experimental_setup.tex:sec:setup-null | skeleton |
| (in 7.3) | (left out) | Slow and fast interaction covered by the scenarios | ch5_experimental_setup.tex: subsection "Regimes, and why the library spans them" | skeleton |
| 7.4 | section | Recording the data | ch5_experimental_setup.tex:sec:setup-logging | skeleton |
| (in 7.4) | (left out) | Why the data are recorded onboard | ch5_experimental_setup.tex: subsection "Why the dataset is recorded onboard" | skeleton |
| (in 7.4) | (left out) | What is recorded | ch5_experimental_setup.tex:sec:setup-recorded | skeleton |
| (in 7.4) | (left out) | Matching the clocks of the quadrotors | ch5_experimental_setup.tex: subsection "Time alignment across vehicles" | skeleton |
| 7.5 | section | Procedure | ch5_experimental_setup.tex:sec:setup-protocol | skeleton |
| (in 7.5) | (left out) | Hardware checks before the study | ch5_experimental_setup.tex:sec:setup-gate | skeleton |
| (in 7.5) | (left out) | Training flights for the neural network | ch5_experimental_setup.tex:sec:setup-collect | skeleton |
| (in 7.5) | (left out) | The comparison flights | ch5_experimental_setup.tex:sec:setup-campaign | skeleton |
| (in 7.5) | (left out) | How performance is measured | ch5_experimental_setup.tex:sec:setup-metrics | skeleton |
| (in 7.5) | (left out) | Statistical analysis | ch5_experimental_setup.tex:sec:setup-stats | skeleton |
| 7.6 | section | What simulation is used for | ch5_experimental_setup.tex:sec:setup-sim | skeleton |
| 7.7 | section | Limitations of the study | ch5_experimental_setup.tex:sec:setup-validity | skeleton |
| 7.8 | section | Summary | ch5_experimental_setup.tex:sec:setup-summary | skeleton |
| 8 | chapter | Results with Two Quadrotors | ch6_results_2robot.tex:ch:results2 | skeleton |
| 8.1 | section | Overview of the flights | ch6_results_2robot.tex:sec:res2-overview | skeleton |
| 8.2 | section | Position and attitude accuracy | ch6_results_2robot.tex:sec:res2-tracking | skeleton |
| 8.3 | section | Control effort and safety | ch6_results_2robot.tex:sec:res2-effort | skeleton |
| 8.4 | section | Prediction with a neural network (Strategy 2) | ch6_results_2robot.tex:sec:res2-nn | skeleton |
| 8.5 | section | Measurement and prediction combined (Strategy 3) | ch6_results_2robot.tex:sec:res2-hybrid | skeleton |
| 8.6 | section | Feedback linearisation (Strategies 4 to 6) | new (not yet in the draft) | skeleton |
| 8.7 | section | Summary: which strategy works best, and when | ch6_results_2robot.tex:sec:res2-summary | skeleton |
| 9 | chapter | Results with Three Quadrotors | ch7_results_multirobot.tex:ch:results3 | skeleton |
| 9.1 | section | The three-quadrotor flights | ch7_results_multirobot.tex:sec:res3-campaign | skeleton |
| 9.2 | section | Reference flights and the smallest measurable difference | ch7_results_multirobot.tex:sec:res3-null | skeleton |
| 9.3 | section | Does the two-quadrotor model work for three quadrotors? | ch7_results_multirobot.tex:sec:res3-transfer | skeleton |
| 9.4 | section | Summary | ch7_results_multirobot.tex:sec:res3-summary | skeleton |
| 10 | chapter | Discussion | ch8_discussion.tex:ch:discussion | skeleton |
| 10.1 | section | RQ1: Measuring versus predicting the disturbance | ch8_discussion.tex:sec:disc-rq1 | skeleton |
| 10.2 | section | RQ2: Does the answer depend on the type of flight? | ch8_discussion.tex:sec:disc-rq2 | skeleton |
| 10.3 | section | RQ3: From two-quadrotor training to three-quadrotor flights | ch8_discussion.tex:sec:disc-rq3 | skeleton |
| 10.4 | section | RQ4: Cost versus benefit | ch8_discussion.tex:sec:disc-rq4 | skeleton |
| 10.5 | section | What this thesis contributes | ch8_discussion.tex:sec:disc-contrib | skeleton |
| 10.6 | section | Limitations | ch8_discussion.tex:sec:disc-validity | skeleton |
| 10.7 | section | How well the model assumptions held | ch8_discussion.tex:sec:disc-assumptions | skeleton |
| 10.8 | section | The uncorrected torque disturbance | ch8_discussion.tex:sec:disc-moment | skeleton |
| 10.9 | section | Fixed gains and what the comparison covers | ch8_discussion.tex:sec:disc-frozen | skeleton |
| 11 | chapter | Conclusion | ch9_conclusion.tex:ch:conclusion | skeleton |
| 11.1 | section | Summary | ch9_conclusion.tex:sec:conclusion-summary | skeleton |
| 11.2 | section | Answers to the research questions | ch9_conclusion.tex:sec:conclusion-rq | skeleton |
| 11.3 | section | Practical advice | ch9_conclusion.tex:sec:conclusion-engineering | skeleton |
| 11.4 | section | Future work | ch9_conclusion.tex:sec:conclusion-future | skeleton |
| 11.5 | section | Final remark | ch9_conclusion.tex:sec:conclusion-close | skeleton |
| A | chapter | List of symbols | appendix_symbols.tex:app:symbols | skeleton |
| B | chapter | Code and data | appendix_artefacts.tex:app:artefacts | skeleton |
| C | chapter | The tuning simulator in detail | appendix_simulator.tex:app:simulator | skeleton |
| - | back | Bibliography | thesis_draft.tex (\bibliography{../references}) | skeleton |

## Headings that differ from the unofficial draft

- **- Use of generative AI tools**: Heading only; the table stays in the draft until moved.
- **- List of figures**: NEW: the draft has no list of figures.
- **- List of tables**: NEW: the draft has no list of tables.
- **- List of abbreviations**: MOVED to the front matter from Appendix A.
- **1.3 What is missing**: PLAIN WORDING (2026-12-02): was "Gap".
- **1.8 Structure of the thesis**: PLAIN WORDING (2026-12-02): was "Outline".
- **2.1 How a quadrotor moves and is controlled**: PLAIN WORDING (2026-12-02): was "Multirotor dynamics and baseline control".
- **2.2 How the airflow of one quadrotor affects another**: PLAIN WORDING (2026-12-02): was "Aerodynamic interaction in multirotor teams".
- **2.3 Measuring the disturbance during flight**: PLAIN WORDING (2026-12-02): was "Reactive compensation: measuring the residual online".
- **2.4 Predicting the disturbance from the neighbours' positions**: PLAIN WORDING (2026-12-02): was "Predictive compensation: learning the residual from relative state".
- **(in 2.4) Adding up the effect of each neighbour**: Promoted from a labelled paragraph to a subsection, so it appears in the table of contents; it is cross-referenced like a section. PLAIN WORDING (2026-12-02): was "The superposition assumption". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 2.4 when moved.
- **2.5 How the prediction is used by the controller**: PLAIN WORDING (2026-12-02): was "Injecting the prediction: the controller matters".
- **2.6 Learning the correction directly (reinforcement learning)**: PLAIN WORDING (2026-12-02): was "Learning the compensation directly".
- **2.7 Combining measurement and prediction**: PLAIN WORDING (2026-12-02): was "Hybrid reactive and predictive compensation".
- **2.8 How published methods are tested**: PLAIN WORDING (2026-12-02): was "How these methods are evaluated".
- **(in 2.8) Existing comparisons**: Promoted from a labelled paragraph to a subsection (same reason as above). PLAIN WORDING (2026-12-02): was "Comparisons that do exist". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 2.8 when moved.
- **2.9 Automatic tuning of controller gains**: PLAIN WORDING (2026-12-02): was "Automatic controller tuning".
- **2.10 Summary and what is missing**: PLAIN WORDING (2026-12-02): was "Summary and gap".
- **3 Quadrotor Model and Disturbance Force**: PLAIN WORDING (2026-12-02): was "System Modelling and Residual-Force Formulation".
- **3.1 Notation**: PLAIN WORDING (2026-12-02): was "Notation and conventions".
- **3.2 Quadrotor motion model with a disturbance term**: PLAIN WORDING (2026-12-02): was "Rigid-body model with a residual wrench".
- **3.3 Measuring the disturbance**: PLAIN WORDING (2026-12-02): was "Measuring the residual".
- **(in 3.3) What the measurement needs and when it fails**: PLAIN WORDING (2026-12-02): was "What this measurement requires, and how it fails". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 3.3 when moved.
- **(in 3.3) Sign of the correction in the controller**: PLAIN WORDING (2026-12-02): was "Sign convention in the control law". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 3.3 when moved.
- **3.4 Predicting the disturbance from the neighbours' positions**: PLAIN WORDING (2026-12-02): was "Predicting the residual from relative state".
- **(in 3.4) The neural network (deep sets)**: PLAIN WORDING (2026-12-02): was "Deep-sets parameterisation". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 3.4 when moved.
- **(in 3.4) Adding up the effect of each neighbour**: PLAIN WORDING (2026-12-02): was "The superposition assumption". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 3.4 when moved.
- **(in 3.4) Which neighbours enter the network**: PLAIN WORDING (2026-12-02): was "Input conditioning". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 3.4 when moved.
- **(in 3.4) Scaling of the network inputs**: PLAIN WORDING (2026-12-02): was "Normalisation". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 3.4 when moved.
- **3.5 Assumptions and their limits**: PLAIN WORDING (2026-12-02): was "Assumptions and where they fail".
- **4.1 Strategy 0: geometric controller without correction**: RESTRUCTURED (author, 2026-12-02): no separate base-controller section; the base controller (draft 4.1: position and attitude loops, gains, rates, switches) is described here, as Strategy 0 is that controller with every switch off.
- **(in 4.1) Position control**: PLAIN WORDING (2026-12-02): was "Position loop". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 4.1 when moved.
- **(in 4.1) Attitude control**: PLAIN WORDING (2026-12-02): was "Attitude loop". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 4.1 when moved.
- **(in 4.1) Gains and parameters**: PLAIN WORDING (2026-12-02): was "Parameters". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 4.1 when moved.
- **(in 4.1) Update rates**: PLAIN WORDING (2026-12-02): was "Rates". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 4.1 when moved.
- **(in 4.1) Choosing the strategy with on/off switches**: PLAIN WORDING (2026-12-02): was "Runtime selection". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 4.1 when moved.
- **4.2 Strategy 1: correcting with the measured disturbance (INDI)**: RESTRUCTURED (author, 2026-12-02): describes only what differs from Strategy 0.
- **4.3 Strategy 2: correcting with a predicted disturbance (neural network)**: RESTRUCTURED (author, 2026-12-02): describes only what differs from Strategy 0.
- **4.4 Strategy 3: measurement and prediction combined**: RESTRUCTURED (author, 2026-12-02): describes only what differs from Strategies 1 and 2.
- **5.1 Strategy 4: Nominal-FBL, without a disturbance model**: RESTRUCTURED (author, 2026-12-02): own chapter for FBL; each variant is its own strategy (draft 4a -> Strategy 4). Names as in Hsieh et al. 2026 (hsieh2026flatness.pdf, Sec. 5.2): Nominal-FBL, ROM-FBL, Learned-FBL.
- **5.2 Strategy 5: ROM-FBL, with a physical downwash model**: RESTRUCTURED (author, 2026-12-02): draft 4b -> Strategy 5; describes only what differs from Strategy 4. Names as in Hsieh et al. 2026 (hsieh2026flatness.pdf, Sec. 5.2): Nominal-FBL, ROM-FBL, Learned-FBL.
- **5.3 Strategy 6: Learned-FBL, physical model plus neural network**: RESTRUCTURED (author, 2026-12-02): draft 4c -> Strategy 6; describes only what differs from Strategy 5. Names as in Hsieh et al. 2026 (hsieh2026flatness.pdf, Sec. 5.2): Nominal-FBL, ROM-FBL, Learned-FBL.
- **5.4 All seven strategies side by side**: RESTRUCTURED (author, 2026-12-02): draft summary and fairness sections merged: one overview of all seven strategies, what they share and the limits of the comparison.
- **6 Automatic Gain Tuning**: NEW CHAPTER (decision 2026-12-02): auto-tuning gets its own chapter after Control Architectures; built from draft 5.5 (Gain tuning, removed from Experimental Setup) and Appendix C. Later chapters shift by one. PLAIN WORDING (2026-12-02): was "Gain Tuning with a Common Simulator".
- **6.1 Why the gains are tuned automatically**: NEW CHAPTER (decision 2026-12-02); from the opening paragraph of draft 5.5. PLAIN WORDING (2026-12-02): was "Why automatic tuning".
- **6.2 The tuning method (DiffCoTune)**: From draft 5.5.1. SIMPLIFIED (official version only, 2026-12-02): "split-alternate" dropped from the heading.
- **6.3 Differences from the original method**: NEW: the draft has no deviation list; the audit lists eleven deviations from Krishna et al.
- **6.4 The simulator**: SIMPLIFIED (official version only, 2026-12-02): one section without subsections; covers the two simulators (firmware and differentiable copy, audit deviation 11), the parameters and their sources, the validation against real flights and the known limitations. Details stay in Appendix C. PLAIN WORDING (2026-12-02): was "The common simulator".
- **6.5 The two cost functions and the simulator fit**: SIMPLIFIED (official version only, 2026-12-02): draft 5.5.2 and 5.5.3 merged. When moved: since rule RF (2026-12-02) only the downwash and plume strengths are refitted; the draft still lists thrust factor, motor time constant and rpm delay. PLAIN WORDING (2026-12-02): was "Objectives and the per-round simulator fit".
- **6.6 Step size limit and safety rules**: From draft 5.5.4, extended by the safety rules (preview, R3/RS, RO). PLAIN WORDING (2026-12-02): was "Step limit and safety rules".
- **6.7 Tuning flights and final gains**: SIMPLIFIED (official version only, 2026-12-02): draft 5.5.5 and 5.5.7 merged. PLAIN WORDING (2026-12-02): was "Tuning flights and frozen gains".
- **6.8 Summary**: NEW: chapter summary, as in the other chapters.
- **7 Experimental Setup and Procedure**: Renumbered 5 -> 6. Section 5.5 Gain tuning REMOVED (not replaced by a pointer heading: an empty one-line section would break the flow; the chapter order already puts tuning just before it). PLAIN WORDING (2026-12-02): was "Experimental Setup and Protocol".
- **7.1 Quadrotors and hardware**: PLAIN WORDING (2026-12-02): was "Platform".
- **7.2 Flight area**: PLAIN WORDING (2026-12-02): was "Flight volume".
- **7.3 The flight scenarios**: PLAIN WORDING (2026-12-02): was "The formation library".
- **(in 7.3) Reference flights at the same height**: PLAIN WORDING (2026-12-02): was "The null scenarios". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 7.3 when moved.
- **(in 7.3) Slow and fast interaction covered by the scenarios**: PLAIN WORDING (2026-12-02): was "Regimes, and why the library spans them". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 7.3 when moved.
- **7.4 Recording the data**: PLAIN WORDING (2026-12-02): was "Measurement and logging".
- **(in 7.4) Why the data are recorded onboard**: PLAIN WORDING (2026-12-02): was "Why the dataset is recorded onboard". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 7.4 when moved.
- **(in 7.4) What is recorded**: LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 7.4 when moved.
- **(in 7.4) Matching the clocks of the quadrotors**: PLAIN WORDING (2026-12-02): was "Time alignment across vehicles". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 7.4 when moved.
- **7.5 Procedure**: PLAIN WORDING (2026-12-02): was "Protocol".
- **(in 7.5) Hardware checks before the study**: PLAIN WORDING (2026-12-02): was "Hardware gate". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 7.5 when moved.
- **(in 7.5) Training flights for the neural network**: PLAIN WORDING (2026-12-02): was "Data collection". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 7.5 when moved.
- **(in 7.5) The comparison flights**: PLAIN WORDING (2026-12-02): was "Comparison campaign". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 7.5 when moved.
- **(in 7.5) How performance is measured**: PLAIN WORDING (2026-12-02): was "Metrics". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 7.5 when moved.
- **(in 7.5) Statistical analysis**: PLAIN WORDING (2026-12-02): was "Statistical treatment". LEFT OUT for now (official version only, 2026-12-02): no third-level headings; this content goes into section 7.5 when moved.
- **7.6 What simulation is used for**: PLAIN WORDING (2026-12-02): was "The role of simulation".
- **7.7 Limitations of the study**: PLAIN WORDING (2026-12-02): was "Threats to validity".
- **8 Results with Two Quadrotors**: Renumbered 6 -> 7. Section "Loop attribution" (draft sec:res2-attribution) REMOVED for now (decision 2026-12-02). Strategy 4 results section 7.6 restored with the paper's names. PLAIN WORDING (2026-12-02): was "Two-Robot Experimental Results".
- **8.1 Overview of the flights**: PLAIN WORDING (2026-12-02): was "Experimental campaign overview".
- **8.2 Position and attitude accuracy**: PLAIN WORDING (2026-12-02): was "Tracking and attitude".
- **8.4 Prediction with a neural network (Strategy 2)**: PLAIN WORDING (2026-12-02): was "Predictive strategy (Strategy 2)".
- **8.5 Measurement and prediction combined (Strategy 3)**: PLAIN WORDING (2026-12-02): was "Hybrid strategy (Strategy 3)".
- **8.6 Feedback linearisation (Strategies 4 to 6)**: RESTORED (author, 2026-12-02): the draft compares Strategies 0-4 in this chapter but has no Strategy 4 section. Names as in Hsieh et al. 2026 (hsieh2026flatness.pdf, Sec. 3.3 and Sec. 5.2): 'feedback linearization (FBL) controller'; hardware variants Nominal-FBL, ROM-FBL, Learned-FBL (= draft Strategies 4a, 4b, 4c). British spelling 'linearisation' kept as in the rest of the thesis.
- **8.7 Summary: which strategy works best, and when**: PLAIN WORDING (2026-12-02): was "Summary --- when which strategy".
- **9 Results with Three Quadrotors**: Renumbered 7 -> 8 and RENAMED from "Multi-Robot and Scaling Results" (vehicle scope: two, then three vehicles; decision 2026-12-02). Draft sections sec:res3-n4sketch and sec:res3-limitation REMOVED (out of scope). Draft section sec:res3-transfer kept as 8.3 under a simpler heading. PLAIN WORDING (2026-12-02): was "Three-Robot Results".
- **9.1 The three-quadrotor flights**: PLAIN WORDING (2026-12-02): was "Three-robot comparison campaign".
- **9.2 Reference flights and the smallest measurable difference**: PLAIN WORDING (2026-12-02): was "Null scenarios and the measurement floor".
- **9.3 Does the two-quadrotor model work for three quadrotors?**: RESTORED and RENAMED (official version, 2026-12-02): draft "Transfer penalty for the summed predictor". Same content (RQ3): how much the prediction error grows when the model trained only on two-robot flights is used on three-robot formations it has not seen in training. PLAIN WORDING (2026-12-02): was "Generalisation to unseen three-robot formations".
- **9.4 Summary**: PLAIN WORDING (2026-12-02): was "Chapter summary".
- **10 Discussion**: Renumbered 8 -> 9.
- **10.1 RQ1: Measuring versus predicting the disturbance**: PLAIN WORDING (2026-12-02): was "RQ1 --- Reactive versus predictive compensation under identical conditions".
- **10.2 RQ2: Does the answer depend on the type of flight?**: PLAIN WORDING (2026-12-02): was "RQ2 --- Regime dependence".
- **10.3 RQ3: From two-quadrotor training to three-quadrotor flights**: PLAIN WORDING (2026-12-02): was "RQ3 --- Two-robot training on three-robot formations".
- **10.4 RQ4: Cost versus benefit**: PLAIN WORDING (2026-12-02): was "RQ4 --- Cost versus performance".
- **10.5 What this thesis contributes**: PLAIN WORDING (2026-12-02): was "Contributions revisited".
- **10.6 Limitations**: PLAIN WORDING (2026-12-02): was "Threats to validity, revisited".
- **10.7 How well the model assumptions held**: PLAIN WORDING (2026-12-02): was "The modelling assumptions, revisited".
- **10.8 The uncorrected torque disturbance**: PLAIN WORDING (2026-12-02): was "The uncompensated moment residual".
- **10.9 Fixed gains and what the comparison covers**: PLAIN WORDING (2026-12-02): was "Frozen gains and the scope of the comparison".
- **11 Conclusion**: Renumbered 9 -> 10.
- **11.3 Practical advice**: PLAIN WORDING (2026-12-02): was "Engineering takeaway".
- **11.5 Final remark**: PLAIN WORDING (2026-12-02): was "Closing remark".
- **A List of symbols**: Renamed from "List of symbols and abbreviations": the abbreviations get their own front-matter list ("List of abbreviations") next to the lists of figures and tables, as asked for the official version.
- **B Code and data**: PLAIN WORDING (2026-12-02): was "Reproducibility and artefacts".
- **C The tuning simulator in detail**: PLAIN WORDING (2026-12-02): was "The simulator used for tuning".
- **- Bibliography**: Empty heading; no references.bib copied yet.
- **Removed (decision 2026-12-02):** draft 5.5 Gain tuning (moved into the new Chapter 5); draft 6.5 Loop attribution; draft sections sec:res3-n4sketch and sec:res3-limitation of the three-robot chapter (vehicle scope).
- **Renumbering (2026-12-02, second change):** draft Chapter 4 split into Chapter 4 (Strategies 0-3) and Chapter 5 (FBL, Strategies 4-6); tuning is Chapter 6, setup 7, two-quadrotor results 8, three-quadrotor results 9, discussion 10, conclusion 11.
- **Seven strategies (official version):** draft Strategy 4a/4b/4c = official Strategy 4/5/6 (Nominal-, ROM-, Learned-FBL). The draft keeps 4a/4b/4c until the author decides.
- **Vehicle scope check:** every heading of the official version was checked; none refers to more than three vehicles.
- **Not included as headings:** the draft's other `\paragraph` headings (for example "The law", "Reference", "Deviations" in the strategy sections); they stay paragraphs inside their sections.

## Notes for moving content into Chapter 6 (tuning)

- The common simulator (candidate KD) is a proposal awaiting the author's sign-off (freeze package of 2026-12-03); 6.4 states parameters only once it is frozen.
- 6.6: the draft's list of fitted parameters predates rule RF (2026-12-02); use the audit's method statement.
- Rules RF, RO and the flight voltage are adopted for S0-S3; for the FBL strategies (4-6) the tuning branch does not yet have them (audit, 2026-12-02), so "identical procedure" holds for S0-S3 only until that is decided.

## Official-only simplifications (2026-12-02, not decisions for the draft)

- Tuning chapter without subsections (8 sections instead of 10 plus 4 subsections).
- No third-level headings (x.y.z) anywhere: every former subsection is listed above as (left out) with the section it goes into; the .tex files keep a comment line for each.
- Simpler headings: 8.3 "Generalisation to unseen three-robot formations" (draft: Transfer penalty for the summed predictor); 4.6 and 7.6 use the FBL names of Hsieh et al.
- These make the first version for the supervisor simpler; they may come back later.

## Decisions to apply later to the unofficial draft (not applied to docs/thesis/ yet)

1. Auto-tuning as its own chapter after Control Architectures, built from draft 5.5 and Appendix C; section 5.5 leaves Experimental Setup; Appendix C stays as the detailed simulator appendix.
2. Remove the results section Loop attribution (draft sec:res2-attribution) for now.
3. Vehicle scope two, then three vehicles: remove draft sections sec:res3-n4sketch and sec:res3-limitation, rename Chapter 7 to Three-Robot Results, and remove every mention of larger teams elsewhere in the draft (text, future work).

## One-sentence previews (2026-12-02)

Every chapter and section carries one short sentence (comment line % PREVIEW above it) saying what it will contain. The sentences describe content only, never results. They are replaced by the real text when content is moved.

## Plain wording (2026-12-02, official version only)

All headings were rewritten in plain words (for example Threats to validity -> Limitations of the study; Regimes -> slow and fast interaction; quadrotors instead of robots, vehicles or drones (the platform is a quadrotor; the title keeps "multirotor" for the general class)). The previous wording of each changed heading is in the notes above, so the draft labels can still be matched.

## Proposals for the author (not applied)

- The thesis title is unchanged ("Comparison of Control Strategies for Interaction-Force Aware Multirotor Teams"). A plainer title is possible, for example "Comparing Ways to Handle Air Disturbances Between Quadrotors Flying Close Together"; author decision.
- Declaration placement (before or after the title page) is still the open question of the draft's todo.
