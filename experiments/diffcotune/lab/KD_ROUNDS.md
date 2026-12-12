# KD rounds: state of the auto-tuning per controller (lab agent, 8 Dec 2026)

Naming from 8 Dec: "rom" and "both" mean the restarted runs (C_D 0.50, both with the retrained net); the old ones are always called "pre-refit". Folder names keep the suffixes.

Plan: 10 rounds per controller (rounds 0-9). Best round = lowest total real cost (position part + attitude part), not lowest RMS. Cost / RMS are the mean over the 5 tuning scenarios (A1, A8, A4, CIRCLE, FIG8) of the real flights.
Reporting: keep-best over all rounds so far and, for the record, over the protocol rounds 0-5 only. S rounds 6+ were first labelled "extension round N (beyond protocol)"; with the 10-round plan they are regular rounds (the commit messages of 6 Dec still say extension).

| Controller | Ingested | Best round (cost, RMS) | Best, rounds 0-5 only | Next gains |
|---|---|---|---|---|
| S0 | 0-9 | **r9** (0.00166, 3.22 cm) | r5 (0.01159, 6.31 cm) | finished (round 9 was the last) |
| S1 | 0-9 | r2 (0.00188, 2.27 cm) | r2 | finished (round 9 was the last; 0.00252, 2.15 cm) |
| S2 | 0-9 | **r9** (0.00643, 3.46 cm) | r5 (0.01315, 5.48 cm) | finished (round 9 was the last) |
| S3 | 0-9 | r8 (0.00161, 1.92 cm); r9 0.00206, 1.95 cm | r5 (0.00191, 2.20 cm) | finished (round 9 was the last) |
| FBL base | 0-5 | r3 (0.00873, 7.25 cm); r5 0.01114 (6.77 cm) | r1 (0.00921, 9.08 cm) | round 6 ready |
| FBL rom (pre-refit, old folder) | 0-3 | r2 (0.00721, 7.81 cm) | r2 | record only, not continued |
| FBL both (pre-refit, old folder) | 0-2 | r1 (0.00889, 9.11 cm) | r1 | record only, not continued |
| FBL rom (new; folder `FBLrom_cd050`) | 0-4 | r1 (0.00893, 8.49 cm); r2 0.00894 (7.84 cm), r3 0.00929 (7.52 cm), r4 0.00902 (6.93 cm) | r1 | round 5 ready |
| FBL both (new; folder `FBLboth_cd050_nnr01`) | 0-4 | **r0** (0.00867, 8.97 cm); r3 0.01164 (7.30 cm), r4 0.00946 (6.92 cm) | r0 | round 5 ready |

## 2026-12-07: FBL pause lifted, image change, restart of rom and both
* **FBL pause lifted 12-07; lag = estimator drag default 0, kept for all controllers** ("lag investigation closed 12-06: no setup change"). The 12-06 pause section below is superseded.
* **Image change (planned flash, lab 12-07):** both drones get `fbl_v2b_dshot_usd128_nnr01_candidate.bin`, sha256 `460752948c2518ba005e59e984395a77cbb13eccba4fb95a256c0b8cc64fe011` (a152c922 + 104 net-weight bytes; S0-S3 and base code byte-identical). Earlier image: a152c922.
* **Restart:** FBL rom restarts from round 0 with C_D 0.50 (new folder `lab_fbl/FBLrom_cd050`, merged flights `rounds_kd/FBL/rom_cd050`, desk state `results/kd81/FBLrom_cd050`); FBL both restarts from round 0 with C_D 0.50 and the retrained net (`FBLboth_cd050_nnr01`, `rounds_kd/FBL/both_cd050_nnr01`). The old `FBLrom` / `FBLboth` folders stay untouched as the **pre-refit** record. FBL base continues in `FBLbase` (no restart; base round 4 gains exist in the desk tree and are released). All controllers up to 10 rounds, one flight per scenario, uSD only.
* Order: rom_cd050 round 0, both_cd050_nnr01 round 0, base next round; S0-S3 extension rounds in between; FBL desk steps first, max one FBL + one S, pair only if MemAvailable >= 26 GB.

## (superseded 12-07) FBL PAUSED 12-06, lag investigation (user order, overrides everything below)
**FBL paused 12-06, lag investigation; all FBL rounds so far may restart.** No new FBL flights and no new FBL desk steps (base, rom, both). No flash. Steps that were running finished (never killed): FBL base round 3 step -> base round 4 gains and FBL both round 2 step -> both round 3 gains exist ONLY in the desk tree (`results/kd81/FBLbase/round_4`, `FBLboth/round_3`; previews passed) and are NOT copied to the lab tree and must NOT be flown. S0-S3 rounds continue as before.

## FBL priority and pause (user decision, 6 Dec; superseded by the lag-investigation pause above)
* Priority: FBL base flights and desk steps first. S rounds only in spare time.
* rom and both: no new flights. They restart from round 0 with a refitted C_D and a retrained net after the user's decision. Running / queued rom and both desk steps finish; every rom and both round is marked **pre-refit** (rounds flown and gains computed before the refit): rom rounds 0-3 (round 3 gains exist, unflown), both rounds 0-2 (round 3 gains not yet computed).

## Preview validity (FBL variant bug, fix b3b88c51 on feature/diffcotune-fbl)
Desk steps that started before the fix tuned and previewed with a simulator that flew every FBL variant as "both": the previews of base round 2, rom round 2 and both round 2 gains (from the round-1 steps) and of base round 1, rom round 1 and both round 1 gains (from the round-0 steps) are **not valid (variant bug)**; the gains themselves are valid as flown. First steps on the fixed environment: base round 2 (gains for round 3), rom round 2 (gains for round 3), both round 2 (gains for round 3).

## Notes
* Base round 2: RMS 7.96 cm (better than round 1) but total cost 0.01045 > 0.00921 because the attitude part rose 4x (0.00412 vs 0.00096); keep-best stays round 1.
* Real results are mean 3-D RMS in cm of the 5 tuning flights; per-round numbers are in `results/kd81/<C>/round_N/report.json` of the sim worktree and `lab_fbl/FBL<v>/round_N/report.md` / `lab/kd_round1/<C>/round_N/report.md`.
