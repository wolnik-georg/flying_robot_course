# Thesis text

Actual thesis prose, as opposed to the planning documents in [`../`](../).

State 2026-11-30 (round 5): 67 pages, about 29 000 words, no figures yet. Ch1–5 drafted (method
text, no results); Ch6–9 skeletons with placeholders that stay blank until the comparison is flown.
Per-chapter state and open markers: [`../thesis_writing/ONBOARDING_REPORT.md`](../thesis_writing/ONBOARDING_REPORT.md).

## Building

```bash
latexmk -pdf thesis_draft.tex        # in a scratch copy of docs/thesis + docs/references.bib, not here
latexmk -pdf ch2_standalone.tex      # one chapter; cross-chapter refs will be undefined
latexmk -C                           # clean
```

Build the combined document when you care about cross-references: Chapter 3 refers back into
Chapter 2, so the standalone builds legitimately report those as undefined.

## Frame convention

**z-up (ENU); gravity acts along $-e_3$.** This matches `firmware_app/src/lib.rs` and Crazyswarm2.
`../04_Unified_Residual_Wrench_Model.md` was written with the opposite sign and is superseded on
that point by Chapter 3 §3.1–3.2. Getting this wrong flips the sign of every compensation term.

`preamble_draft.tex` exists **only** for drafting. It degrades gracefully where packages are
missing (`siunitx` is stubbed if absent) and renders forward references to unwritten chapters as
`[?]` via `\chapref`. The real thesis preamble should require `siunitx` properly and define
`\newcommand{\chapref}[1]{\ref{#1}}`.

Bibliography: [`../references.bib`](../references.bib). PDFs: [`../papers/`](../papers/).

## Before editing — citation discipline

**Every factual claim about prior work must be traceable to
[`../20_Verified_Claims.md`](../20_Verified_Claims.md)**, which records each claim in the source's
own words and states how deeply that source was read.

Do **not** cite [`../02_Literature_Matrix.md`](../02_Literature_Matrix.md) or
`flying_drone_stack/paper_summaries.md`. They are our own notes, and two misattributions in this
project came from treating them as sources — see
[`../17_Source_Ledger_and_Citation_Discipline.md`](../17_Source_Ledger_and_Citation_Discipline.md) §1.

`\todo{}` markers in the text are real open items, not placeholders for prose. Each names what has
to be checked and where.

## The separation Chapter 4 must not lose

Every strategy is presented as **what we implement** (verifiable against
`firmware_app/src/lib.rs` and `residual_nn.rs`) and **the reference method** (cited, with
deviations stated). These are never merged into one sentence: our implementations are
representatives of their families, not reproductions of specific papers, and RQ1's validity rests
on that distinction being visible to the reader.

Implementation status is stated honestly per strategy: Strategies 0–3 and the three FBL
variants are implemented; the final FBL version has not yet been flown. **Do not describe an
unimplemented strategy as though it exists.**

## Chapter 5 describes the design; results stay out

Pilot, training and tuning flights exist, but the comparison has not been flown. Chapter 5 states
the design and the methods (including the DiffCoTune tuning procedure) without tuned gains or
results; switch to past tense section by section once the campaign is flown, and record protocol
deviations there.

## Chapter 1 promises what Chapters 2–5 deliver

Written last of the unblocked chapters, on purpose. Its five contributions correspond one-to-one to
C1–C5 in [`../19_Contribution_Statement.md`](../19_Contribution_Statement.md), and its four research
questions to [`../15_Problem_Statement_and_Research_Questions.md`](../15_Problem_Statement_and_Research_Questions.md).
**If any of those three documents changes, change the other two.** An introduction that promises
something the body does not deliver is the failure mode reviewers find first.
