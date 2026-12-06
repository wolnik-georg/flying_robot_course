# KD rounds: state of the auto-tuning per controller (lab agent, 6 Dec 2026, 18:55)

Plan: 10 rounds per controller (rounds 0-9). Best round = lowest total real cost (position part + attitude part), not lowest RMS. Cost / RMS are the mean over the 5 tuning scenarios (A1, A8, A4, CIRCLE, FIG8) of the real flights.
Reporting: keep-best over all rounds so far and, for the record, over the protocol rounds 0-5 only. S rounds 6+ were first labelled "extension round N (beyond protocol)"; with the 10-round plan they are regular rounds (the commit messages of 6 Dec still say extension).

| Controller | Ingested | Best round (cost, RMS) | Best, rounds 0-5 only | Next gains |
|---|---|---|---|---|
| S0 | 0-7 | r7 (0.00336, 4.19 cm) | r5 (0.01159, 6.31 cm) | round 8 ready |
| S1 | 0-7 | r2 (0.00188, 2.27 cm) | r2 | round 8 flown, not yet ingested; round 9 gains ready |
| S2 | 0-5 | r5 (0.01315, 5.48 cm) | r5 | round 6 flown, not yet ingested; round 7 gains ready |
| S3 | 0-7 | r5 (0.00191, 2.20 cm) | r5 | round 8 ready |
| FBL base | 0-2 | r1 (0.00921, 9.08 cm) | r1 | round 3 flown, step queued |
| FBL rom (pre-refit) | 0-2 | r2 (0.00721, 7.81 cm) | r2 | round 3 ready, NOT flown (paused) |
| FBL both (pre-refit) | 0-1 | r1 (0.00889, 9.11 cm) | r1 | round 2 flown, step running |

## FBL PAUSED 12-06, lag investigation (user order, overrides everything below)
**FBL paused 12-06, lag investigation; all FBL rounds so far may restart.** No new FBL flights and no new FBL desk steps (base, rom, both). No flash. Steps that were running finished (never killed): FBL base round 3 step -> base round 4 gains and FBL both round 2 step -> both round 3 gains exist ONLY in the desk tree (`results/kd81/FBLbase/round_4`, `FBLboth/round_3`; previews passed) and are NOT copied to the lab tree and must NOT be flown. S0-S3 rounds continue as before.

## FBL priority and pause (user decision, 6 Dec; superseded by the lag-investigation pause above)
* Priority: FBL base flights and desk steps first. S rounds only in spare time.
* rom and both: no new flights. They restart from round 0 with a refitted C_D and a retrained net after the user's decision. Running / queued rom and both desk steps finish; every rom and both round is marked **pre-refit** (rounds flown and gains computed before the refit): rom rounds 0-3 (round 3 gains exist, unflown), both rounds 0-2 (round 3 gains not yet computed).

## Preview validity (FBL variant bug, fix b3b88c51 on feature/diffcotune-fbl)
Desk steps that started before the fix tuned and previewed with a simulator that flew every FBL variant as "both": the previews of base round 2, rom round 2 and both round 2 gains (from the round-1 steps) and of base round 1, rom round 1 and both round 1 gains (from the round-0 steps) are **not valid (variant bug)**; the gains themselves are valid as flown. First steps on the fixed environment: base round 2 (gains for round 3), rom round 2 (gains for round 3), both round 2 (gains for round 3).

## Notes
* Base round 2: RMS 7.96 cm (better than round 1) but total cost 0.01045 > 0.00921 because the attitude part rose 4x (0.00412 vs 0.00096); keep-best stays round 1.
* Real results are mean 3-D RMS in cm of the 5 tuning flights; per-round numbers are in `results/kd81/<C>/round_N/report.json` of the sim worktree and `lab_fbl/FBL<v>/round_N/report.md` / `lab/kd_round1/<C>/round_N/report.md`.
