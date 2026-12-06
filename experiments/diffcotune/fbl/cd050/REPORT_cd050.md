# Refit applied in the FBL worktree: C_D 0.50 + retrained net (2026-12-06 evening; desk only, nothing flashed; `~/Desktop/frc_desk_s1gap` untouched)
No `kd*` unit was running when the changes went in (checked before the edit, before the bindings swap and before each job). Jobs `fblcd1`-`fblcd6`, one at a time, MemoryMax 5G, nice 19, MemAvailable 25-26 GB.

## Proof 2: base does not change (before / after, same gains, same beta: kd81/FBLbase/round_4 state)
`invariance.py` -> `before_<variant>.json`, `after_<variant>.json` (torch tuning model `lab_fbl/fbl_model.py` + r33 hook as `round.py` imports it; frsim preview flight with the F4_SIM frsim, seed 2000, preview plant).
| variant | A1 | A8 | A4 |
|---|---|---|---|
| **base** | torch IDENTICAL (sha of x, v, q, w and J, without noise and with noise seed 6000), frsim trace IDENTICAL | IDENTICAL / IDENTICAL | IDENTICAL / IDENTICAL |
| rom | changed / changed (frsim RMS x y z 0.65 0.50 0.72 -> 0.66 0.50 0.66 cm) | changed (0.72 2.20 0.57 -> 0.72 2.23 0.47) | changed (1.91 2.54 0.58 -> 1.91 2.54 0.65) |
| both | changed (1.37 1.81 0.92 -> 0.70 0.82 0.46) | changed (0.87 2.14 1.12 -> 0.78 2.10 0.57) | changed (2.02 2.72 0.89 -> 1.74 2.68 0.61) |
base: neither C_D nor the weights enter (residual off: `fbl_model.flags('base')`, firmware `dw_en 0`), also with the rebuilt simulator bindings. The CIRCLE / FIG8 flights have no peer for any variant (`eq_cd050.log`: FBL CIRCLE identical).

## Proof 3
| check | result |
|---|---|
| eq_check S0-S3 (`eq_cd050.py`, `eq_cd050.log`): frozen frsim export (pin 405091a6) + old bindings vs this frsim + new bindings, options off, seed 3 | S1 A8, S3 A4, S0 A8, S2 A4, S0 A1, S1 A1, S3 CIRCLE: **IDENTICAL** (trace sha); FBL (default both) A1 / A4 / A8 different (intended), FBL CIRCLE identical: PASS |
| frsim files vs the freeze | 27 of 28 byte-identical; `controllers.py` differs by `import os`, the 4 variant lines and `omar.fbl.c_d = 0.50` (`controllers_vs_frozen.diff`, 7 changed lines), sha256 now `85d01137…` (`FROZEN_FRSIM_SHA256.txt` updated) |
| torch model = host build, new values (`forward_check_fbl_r33.py`, `forward_check_cd050.json` / `.log`; noise off, KD and KDfit rows) | **rom 14 / 14, both 14 / 14** (worst both A1 KD 0.36 %, tolerance 0.5 %); base 13 / 14, the one miss = the accepted known item (base A1 KDfit 0.59 %, unchanged) |
| preflight (`preflight_<variant>.log`, `--method ours21`) | **PREFLIGHT PASSED** for base, rom, both; 8d image `fbl_v2b_dshot_usd128_nnr01_candidate.bin` sha256 460752948c25… = its .sha256 file = the expected value; new 8f: `fbl_model.C_D` 0.50 = frsim `c_d` 0.50 = fragment cd 0.50 and `fbl_model.NN` = the simulator firmware's `fbl_nn_weights.c` (max diff 0.0) |

## What was changed
- `proposed_changes.diff` of 89b94a15 applied: `experiments/diffcotune/fbl_model.py` and `lab_fbl/fbl_model.py` (C_D 0.50, new NN), `lab_fbl/round.py`, `lab_fbl/preflight.py`, `simulator/frsim/controllers.py:133` (c_d 0.50), `simulator/_build/crazyflie-firmware/src/modules/src/fbl_nn_weights.c`.
- Simulator bindings rebuilt in a copy (`simulator/_build/cf_cd050_work`, `make bindings_python`), then swapped in: `simulator/_build/crazyflie-firmware/build` (so sha256 `124a9a56…`); the old build is kept as `build.before_cd050` (so `55529009…`). `simulator/` is not tracked by git (as before).
- **cd from one place:** `fbl_model.C_D`; `round.py` (`FBL_FIXED_PARAMS`) and `preflight.py` read it; preflight 8f checks frsim and the sim firmware against it. Hardcoded values left: the definition itself in the two `fbl_model.py` copies (identical line), `simulator/frsim/controllers.py:133` (checked by 8f), the old fragments in `FBLbase` / `FBLrom` / `FBLboth` (cd 0.55, pre-refit; base has `dw_en 0`), the crazyswarm2 branch yaml (0.55, replaced by the fragment at the merge), the image's own default `c_d` 0.43 (`controller_omar_indi.c:90`; overwritten by the prime, read back). No 0.55 left in code.
- preflight 1a now loads the bindings through the simulator's loader (a bare `import cffirmware` failed without the build dir on PYTHONPATH); 8c no longer requires cd 0.55 in the branch yaml (the fragment sets it).
- New round-0 states (preset 1, cd 0.5, ours21, 10 rounds): `lab_fbl/FBLrom_cd050/round_0`, `lab_fbl/FBLboth_cd050_nnr01/round_0`. The old `FBLrom` / `FBLboth` are untouched.
- `lab_fbl/fbl_session.sh` (copy of the lab's file + variant -> state dir map), `apply_gains_fbl.py` and `session_helpers/s_prime.py` taken from the lab checkout (5 Dec versions).
- Dry runs (no drone): `fbl_switch rom|both duo 0` with `FBL_DRY=1` on a scratch copy of the `study_FBL_stock` yaml: fragment of the new dir merged, `cd 0.55 -> 0.5`, `dw_en` / `nn_en` of the variant as integers, prime and readback commands name the new dirs; `fbl_prime` follows. `fbl_round_adopted.sh rom|both 0 <empty folder> <copy of the new state dir>`: state asserts (variant, method) pass, stops at the missing `flights.json` as expected.
- Note for base: future base desk steps write `cd: 0.5` into the base fragment (same `round.py`); with `dw_en 0` it has no effect.

Handover: `experiments/diffcotune/lab_fbl/LAB_HANDOVER_2026-12-07.md`.
