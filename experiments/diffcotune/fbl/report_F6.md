# F6: FBL tuning on the S0-S3 setup (protocol v2.1 'ours21', frozen KD), 3 Dec 2026
Desk only; nothing flown, flashed or pushed. Compared against the S0-S3 desk step of the audit tree (`~/Desktop/frc_desk_audit`, pin 405091a6: `lab/round.py`, `dryrun/loop_lib.py`, `costs.py`, `usd_ingest.py`, `lab/preview.py`, `lab/preflight.py`, `desk_s1_gap/audit_lab_round_c.sh`, `FREEZE_PACKAGE_KD.json`).

| item | S0-S3 | FBL before | FBL now |
|---|---|---|---|
| method | `ours21` | `ours` | `ours21` (`--method ours21`, `fbl_round_adopted.sh`) |
| gain step | linear [0.9, 1.1] x theta per round (`gain_limit 0.10`, `linear_limit`) | symmetric log 1.25 (0.8 / 1.25) | [0.9, 1.1] (preflight 4c) |
| fit states J_sysId | p, v, q, w | p, v, q | p, v, q, w |
| cost J_task | position + attitude, tr(I - R*^T R)/2, weight 1 (`costs.TASK_FORM att`) | position only | same code (`costs.py` identical to the audit's) |
| real-flight cost (usd_ingest) | position + attitude (`trace_cost`) | position only | same (`usd_ingest.py`: only the FBL crash key differed, now removed) |
| lr / epochs / best iterate | 0.01 / 50 + 50 / yes | same | same |
| noise seeds | 2, base 6000 + 2 l | same | same |
| rounds, skip last fit, keep-best, R3 / RS | 6, yes, yes | same | same (round.py unchanged there) |
| fit flags | `--fit-downwash-only --osc-restart --flight-voltage`, `--grad-mode reverse` | same flags (F4) | same (`fbl_round_adopted.sh`); RF = beta factors 2, 3 = downwash and plume |
| simulator | frozen frsim + `KD_frsim_overrides.json` (sha 9b193a74...) | same files, KD tuning model `fbl_model_r33` reads the same file (sha 9b193a74... checked) | same; `simulator/frsim` 28 files sha-checked against the freeze (`FROZEN_FRSIM_SHA256.txt`), eq_check IDENTICAL (`eq_check_f6.log`) |
| preview | `preview.py`, PREVIEW PASSED rule | same file | same (diff to the audit's: sys.path line only) |
| scenarios | A1 A8 CIRCLE FIG8 A4 (cell 1), test A4 cell 2 | same | same (preflight 4b) |
| flight validity (gate, floor rule, R3) | `usd_ingest` gate, floor < 50 % of ref z | same | same |
| **crash tilt** | **70 deg** | 45 deg (frsim `config.CRASH_TILT_DEG['fbl']`) | **70 deg** (user decision 3 Dec, `lab_fbl/crash_limit.py`; frozen `config.py` untouched, sha da51d3ea...; preflight 4e) |

## Crash tilt 70 deg
`crash_limit.py` sets `config.CRASH_TILT_DEG['fbl'] = config.CRASH_TILT_DEG['tree']` in-process. A spawned worker re-imports frsim and does not inherit a runtime change, so the module is imported by `loop_lib`, `fbl_model`, `usd_ingest`, `preview` and `round` (every module a worker or the preview pool can load). Test: a spawn pool worker that only imports `loop_lib` reports `{'tree': 70.0, 'fbl': 70.0}`. `usd_ingest.CRASH_KEY` is always 'tree'. `session.py` runs no episode (it starts `round.py` as a subprocess), so it has no import. Preflight 4e: effective limits config fbl / config tree / loop_lib / usd_ingest all 70, else FAIL; 8b now requires `fbl_model.TILT_CRASH_DEG == 70`.

## Preflight (`fbl/preflight_FBL_ours21.log`)
`/usr/bin/python3 lab_fbl/preflight.py --controller FBL --variant both --method ours21 --yaml <study_FBL_stock yaml>`: **PREFLIGHT PASSED**; 4b (states pvqw, lr 0.01, 50 epochs, limit 0.1, 2 seeds, grad mode cfwd = default table), 4c ([0.9, 1.1]), 4e (70 / 70), 8b all PASS. Check 8d (changed in the follow-up): compares the image on the drones, `fbl_v2b_dshot_usd128_candidate.bin`, with its `.sha256` file and the expected `a152c92219fc...`: PASS.

## What still differs from S0-S3 (listed, not decided)
1. The gain set: 6 FBL gains against 15 (by design). FBL beta = the same 4 factors as S0 / S2 (S1 / S3 have a fifth, the rpm delay; with RF it is not fitted anyway).
2. Tuning model and gradient code: `fbl_model_r33` + `lab_pool_r33_fbl` (FBL law, KD plant, forward gate 41/42 with the accepted A1 base miss, see `report_F4_steps2_3.md`) against `s*_model_r33`; with `--grad-mode reverse` both use torch reverse mode. The default table in `round.py` stays `cfwd` for FBL (as S0-S3), the rounds pass `reverse`.
3. FBL needs `FRSIM_FBL_EKF=1` and `FRSIM_FBL_VARIANT` in the frsim environment (the frozen simulator's opt-in FBL estimator path; `fbl_round_env.sh`).
4. FBL-only opt-ins (model crash guard, rule B, A4 fit rule, resume state) exist in `loop_lib` and are OFF.
5. `loop_lib.py` of the audit has two extra opt-ins (r27 adapter, ratio beta cap), not used by the audit's KD round; not in `lab_fbl`.
6. State file records `fbl_variant`; the gains fragment is `ctrlFbl` (11 values).

## Dry rounds
Second attempt (15:44, 70 deg limit): **dry rounds stopped 2026-12-03 ~16:10 (journal 16:15:04) by user order (via the planning agent); rerun pending, not to be restarted until the user gives the go.** No output from this attempt (31 min in, still in the beta fit). The text below describes the first attempt (45 deg, stopped by user instruction).
Two concurrent dry rounds (run + repeat, 1 worker, MemoryMax 6G, nice 19) on mock flights of the frozen KD plant (`fbl_mock_round0.py`, no real flight with the current FBL code exists) were started at 14:45 with the old 45 deg limit and **stopped at about 15:30 (exact unit stop, user instruction) before finishing**; they are discarded. **They are not rerun yet: the user said they will be done later after the lab.** Command, in `fbl/`: generate flights `. fbl_round_env.sh; python3 fbl_mock_round0.py --state-dir ../lab_fbl/FBLboth --out <logs>`, copy `FBLboth/round_0` into two state folders, then twice `DIFFCOTUNE_POOL=1 ./fbl_round_adopted.sh both 0 <logs> <state>` under `systemd-run --user -p MemoryMax=6G`, compare with `lab/compare_reports.py`. Expected about 3 h with two concurrent runs.
