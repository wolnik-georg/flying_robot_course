# FBL net retrained the paper's way on our Nominal-FBL flights (2026-12-06, desk only; nothing flown, flashed or changed in firmware / simulator / tuning)
Scripts: `run_retrain.py` (driver; imports the existing `knode_train.setup_ode / train_sgd`, `real_data.load_flight / make_pairs`, `real_experiments.residual_pred / score` unchanged; ceiling = `ceiling.py`'s MLP recipe), `tables.py` -> `tables.md`, `per_flight.py` -> `per_flight.md`; results `results.json`, `per_flight.json`, nets `knode_fblbase_*_s*.pth`. Jobs `fblnet1` (test, 1.5 GB peak), `fblnet2` (2195 s), `fblnet3` (per flight), one at a time, MemoryMax 5G, nice 19, CPU.

## 1. The flown net
| item | value |
|---|---|
| file | `experiments/fbl/out/stage4/real_v0/knode_s0977_h4.pth`, sha256 `630683f816a538e221f83975ffae746efc17c3634af2e53b97e8062863c3c2c5` (same file in both worktrees) |
| script | `experiments/fbl/stage4_knode/real_experiments.py --tag s0977_h4 --thrust cmd --thrust-scale 0.977 --hidden-f 4` (authors' ODEFunc via `knode_train.setup_ode`, force net 2 -> 4 -> 3, torque net not trained) |
| training data | Omar-tree S0 flights of `bank_ns2train_2026-10-16/17` (47 after the 3 outliers; 5 validation, 42 training), bottom cf5 |
| inputs | net: the authors' pair features of the bundle (2 inputs); thrust input = command `omar_thrust_si` x 0.977; C_D 0.55; stride 5 (10 ms) |
| result then | validation one-step loss -1.6 % vs ROM; test R2 0.572 vs ROM 0.573 |
| in image a152c922 | `fbl_nn_weights.c` (sha `20125942…`, header: generated from knode_s0977_h4.pth sha 630683f8…) is identical in `fbl_v2b_firmware`, `fbl_v2b_dshot_fw/fw`, snap; its 27 floats equal the .pth's net_f parameters exactly (max diff 0.0); all of them are in `fbl_v2b_dshot_usd128_candidate.bin` (w1 at byte 352 912, b1 353 040, w2 rows 353 104 / 353 168 / 353 232 (struct padded to FBL_NN_HMAX), b2 353 296) |

## 2-3. Data and method
- Flights: `rounds_kd/FBL/<variant>/round_N`, two-drone scenarios A1 / A8 / A4 (uSD merged files only). Train = base round 0 + 1 (6 flights, 59.5 s of 10-ms pairs; one flight = validation, rotating with the seed); held out = base round 2 (3 flights, 28.7 s); test also on all rom (9 flights, 87.9 s) and both (9 flights, 86.2 s) flights. Median horizontal separation 0.02-0.035 m, vertical 0.38 m; cells A1 dz 0.375 hold 15 s, A8 dz 0.375 passes 4, A4 dz 0.4 speed 0.35 m/s offset 0.125 (paper: 28 s, 0.4 m, 0.4 m/s).
- **Thrust input: rotor-speed force from the deck rpm** (real_data `thrust='rpm'`, the 10-22 recommendation), scale 1.0.
- **Label:** FBL logs have no residual (a_res = 0 under FBL); built with the firmware's definition a_res = a_imu - a_rpm = R (acc g - f_rpm / m e3), m 0.0427 (controller mass, as the old labels), deck rpm, 2-pole 30 Hz low-pass at 500 Hz; z scored (as before). Not the firmware-logged label: an assumption to keep in mind.
- Runs: A = C_D fixed 0.55, B = C_D refitted on the 6 base training flights (E1 grid, nets zero) = **0.50**; seeds 0, 1, 2; 1500 iterations, lr 1e-2, hidden 4.

## 4. Result (z residual RMSE, m/s^2; nets mean (min..max) over 3 seeds) — full tables in `tables.md`
| test set | ROM 0.55 (flown) | ROM 0.55 + flown net | ROM 0.236 | ROM 0.50 (refit) | new net A (0.55) | new net B (0.50) | ceiling (r, dz) |
|---|---|---|---|---|---|---|---|
| base held-out r2 | 0.394 | 0.373 (-5.3 %) | 1.157 | 0.320 | 0.290 (0.288..0.292), -26.3 % vs ROM 0.55 | 0.296 (0.293..0.299), -7.4 % vs ROM 0.50 | 0.275 |
| rom flights | 0.384 | 0.364 (-5.2 %) | 1.250 | 0.323 | 0.286 (0.284..0.287), -25.6 % | 0.299 (0.295..0.303), -7.2 % | 0.294 |
| both flights | 0.370 | 0.353 (-4.6 %) | 1.248 | 0.313 | 0.287 (0.285..0.288), -22.4 % | 0.297 (0.292..0.300), -5.1 % | 0.299 |
Per flight (`per_flight.md`, 21 test flights): net B vs ROM 0.50: **A8 and A4: better on all 14 flights (-11.7 … -25.6 %); A1 (static stack): worse on all 7 (+2.2 … +8.0 %)**; median -15.1 %. Net A vs ROM 0.55: better on all 21 (-5.3 … -39.4 %), but ROM 0.50 alone already gives -6 … -30 % of that (the flown C_D 0.55 is too high for these flights).

**Does the new net beat the ROM beyond the seed / flight spread? YES for the moving two-drone scenarios (A8, A4): every seed (spread ~1 %) and every one of the 14 test flights, incl. rom / both flights it never saw, -12 … -26 % against the ROM at the refitted C_D. NO for A1 (static hover under the top drone): slightly worse on every flight.** Against the ROM as flown (C_D 0.55) the gain is larger (-22 … -26 % overall) but about two thirds of it is the C_D correction (0.55 -> 0.50), which needs no net. The new nets are at the (r, dz) ceiling (0.29-0.30 against 0.275-0.30; the ceiling MLP fitted on 6 flights is not a strict bound). The old flown net gives -5 % on these new flights (it was -0 % on its own test set).

## 5. What flying it would take (described, NOT done)
1. Choose the set: net A (keeps the firmware's `ctrlFbl.cd` 0.55) or net B (+ `cd` 0.50 in the yaml); export with the existing `experiments/fbl/stage3_port/export_fbl_nn_weights.py <pth> fbl_nn_weights.c` (records the .pth sha).
2. New image: copy tree of the a152c922 source (`fbl_v2b_dshot_fw` + `usddeck_limit128_ring16k_AB.patch`), only `fbl_nn_weights.c` replaced, same build command / namespace build as REPORT_59 (`reproduce_build_ns.sh`), new sha; desk checks: host residual of the new C file = torch net (bit level as stage 3), floats found in the binary, preflight 8d / card / README sha updated; lab: flash cf5 (the residual is applied only where `dw_en` 1), `check_active_controller.py`, `fbl_bench_check_v2.py` (t_us_max), priming.
3. Simulator / tuning: frsim runs the firmware bindings, so the FBL build of the simulator (`simulator/_build/crazyflie-firmware`) and the torch tuning model (`fbl_model` / `fbl_model_r33` net weights) would need the same weights (a change outside the frozen frsim files, but it changes FBL's simulated behaviour: a fairness / freeze decision); the 'both' tuning rounds restart from round 0 with the new image (rom and base unchanged). Alternative without a net: `cd` 0.55 -> 0.50 for rom / both (yaml only) gives -16 % residual RMSE on these flights; also a protocol decision.
STOP (main agent's check).
