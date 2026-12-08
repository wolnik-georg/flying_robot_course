# Did the retrained net run on board in both_cd050_nnr01, and why no height gain over rom (desk check 2026-12-08; read-only on lab logs, nothing flown/flashed/changed)
Scripts: `replay_nn.py` (point 1, host build = this worktree's bindings with the refit weights), `slope.py`, `net_offset.py` (points 2), `height_effect.py` (point 3). Results: `replay_est.json`, `slope_est.json`, `net_offset.json`, `height_effect.json`, logs `*.log`, replay series `replay_est_*.npz`.
Data: `rounds_kd/FBL/both_cd050_nnr01/round_{0,1}`, `rom_cd050/round_{0,1}`, A1/A8/A4 (+CIRCLE/FIG8 solo). Bottom drone = cf5 (z 0.50 m), top = cf_second. Zone = r < 0.5 m and other drone above, t > 2 s (reproduces the main agent's both A8 r0: mean -1.11 cm, RMS 1.53 cm).

## 1. Replay of the flown law on the logged inputs (nn_en 1 vs nn_en 0), against logged `omar_thrust_si`
Inputs per 2 ms row: logged position/velocity/quaternion/attitude/gyro, ctrltarget pos/vel/acc, jerk = derivative of ctrltarget acc, peer = other drone's logged position every 10 ms (peer timing on the real radio: not found), the round's gains/cd/dw_en from `lab_fbl/<dir>/round_<r>/gains.yaml`.
Absolute RMS (N), zone, nn_en 1 / nn_en 0 (all rows carry a constant offset replay > logged of +0.010 ... +0.026 N, also in the solo CIRCLE/FIG8 flights where no net exists: +0.019 ... +0.024 N; its cause: not found):
| flights | A8 r0 | A8 r1 | A4 r0 | A4 r1 | A1 r0 | A1 r1 |
|---|---|---|---|---|---|---|
| both, RMS nn1 / nn0 | 0.0195 / 0.0282 | 0.0209 / 0.0291 | 0.0189 / 0.0241 | 0.0222 / 0.0286 | 0.0145 / 0.0161 | 0.0157 / 0.0171 |
| rom (control), RMS nn1 / nn0 | 0.0232 / 0.0262 | 0.0147 / 0.0205 | 0.0185 / 0.0239 | 0.0212 / 0.0266 | 0.0113 / 0.0123 | 0.0135 / 0.0147 |
The absolute RMS does NOT discriminate (nn1 is lower also for rom, because the replay offset is smaller when the net lowers thrust). The discriminator used: regress (logged - replay nn0) on (replay nn1 - replay nn0) over t > 2 s (intercept free); slope 1 = net acted, 0 = no net; SE from 2 s block bootstrap:
| flights | A8 r0 | A8 r1 | A4 r0 | A4 r1 | A1 r0 | A1 r1 |
|---|---|---|---|---|---|---|
| both_cd050_nnr01 | **0.97 +- 0.06** | **0.88 +- 0.08** | 1.43 +- 0.18 | 1.79 +- 0.33 | 0.82 +- 0.22 | 4.4 +- 2.8 |
| rom_cd050 (control) | **-0.21 +- 0.10** | **-0.04 +- 0.09** | 0.66 +- 0.34 | 0.67 +- 0.30 | -5.5 +- 1.0 | 2.9 +- 3.2 |
Net effect in the replay (zone mean of thrust nn1 - nn0): A8 -0.0097 N (= -0.23 m/s^2), A4 -0.0049 ... -0.0060 N, A1 -0.0015 N.
Result: **A8 clean: both flights follow the nn_en 1 replay (slope 0.9-1.0), rom flights follow nn_en 0 (slope ~0).** A4: both 1.4-1.8, rom 0.66 (not 0): the A4 split is smaller (net effect 3x smaller than A8, input-correlated errors), rom-both difference +0.8 ... +1.1, but not a clean 0 / 1. A1: the net changes thrust by only 0.0015 N and is almost constant -> not identifiable (slopes meaningless). Direct firmware-side evidence that the image holds the net: preflight 8d/8f (image sha 46075294..., weights = refit net, max diff 0.0), `REPORT_cd050.md`; an onboard log of the net output (ctrlFbl.* variables): not logged in these flights (S0-S3 uSD config), not found.

## 2. Is the net's near-constant z offset downwash or thrust-model bias? (label = a_imu - a_rpm world z, as retrain; ROM C_D 0.50; net = flown refit s3; m/s^2, sample-weighted over all flights of the group)
| window | label mean | ROM mean | net mean (offline torch) | ROM - label | ROM + net - label |
|---|---|---|---|---|---|
| A8 zone (both_cd050_nnr01 / rom_cd050) | -0.22 / -0.20 | -0.41 / -0.43 | +0.23 / +0.24 | -0.19 / -0.23 | +0.05 / +0.02 |
| A8 outside zone | +0.28 / +0.26 | 0.000 | +0.12 / +0.12 | -0.28 / -0.26 | -0.16 / -0.14 |
| A4 zone | -1.13 / -0.97 | -1.29 / -1.13 | +0.13 / +0.14 | -0.16 / -0.16 | -0.03 / -0.02 |
| A4 outside zone | +0.27 / +0.27 | 0.000 | +0.04 / +0.04 | -0.27 / -0.27 | -0.23 / -0.24 |
| A1 (static, always zone) | -2.84 / -2.85 | -2.72 / -2.75 | +0.04 / +0.03 | +0.13 / +0.10 | +0.17 / +0.13 |
| solo CIRCLE / FIG8 (no drone above, no net in the firmware) | +0.32 / +0.30 | - | - | - | - |
| same, rom_cd050 solo | +0.35 / +0.35 | | | | |
| same, base (r0-r2) solo | +0.34 / +0.35 | | | | |
Facts: (a) the label with NO drone above is +0.26 ... +0.36 m/s^2 in every group (two-drone flights outside the zone and solo flights, also base/rom flights that never had a net) -> a bias of a_imu - a_rpm (a_rpm = deck-rpm force with the platform constant) of ~2.8 % of hover thrust, independent of a drone above. (b) The ROM is 0.000 outside the zone, so ROM - label there = -0.26 ... -0.29 = minus that bias. (c) In the A8 zone the net adds +0.23 and ROM - label is -0.19 ... -0.23: the net's offset equals the label bias inside the zone (residual after net +0.02 ... +0.05). (d) Downwash estimate = label - bias (0.27): A8 zone -0.22 - 0.27 = -0.49 vs ROM -0.41 (A4: -1.1 - 0.27 = -1.4 vs ROM -1.2). => the net's near-constant offset is the thrust-model/label bias, not downwash; the ROM already carries the downwash part (within 0.1-0.2). Not found: which part of the bias is a real thrust difference and which is IMU/rpm-model scale (the label cannot separate them); solo flights are +0.07 above the two-drone outside value (0.34 vs 0.27), reason not found.

## 3. Expected height effect (z loop of the round: kp_z / kv_z / ki_z = 11.25/5.4/12 (r0), 12.375/5.94/13.2 (r1); `e'' + kv e' + kp e + ki int e = d(t)`, d = (replay thrust nn1 - nn0)/0.0427; tilt factor ignored; with / without 40 ms actuator lag the result differs by <= 0.04 cm)
Mean height error in the zone, cm (z - ctrltarget_z):
| scenario, round | rom measured | both measured | measured shift rom -> both | predicted shift from the net's offset | measured outside-zone shift |
|---|---|---|---|---|---|
| A8 r0 | +0.14 | -1.11 | **-1.25** | **-0.63** (-0.59 with lag) | +0.40 |
| A8 r1 | -0.08 | -0.61 | **-0.52** | **-0.57** | +0.20 |
| A4 r0 | -0.80 | -0.27 | +0.53 | -0.02 ... +0.08 (net offset small) | -0.29 |
| A4 r1 | -1.19 | -0.81 | +0.38 | +0.06 | +0.21 |
| A1 r0 / r1 | +0.08 / +0.01 | -0.01 / -0.02 | -0.09 / -0.03 | -0.01 / -0.02 | - |
Flight-to-flight spread of the same variant (rom r0 vs r1): A8 0.22 cm, A4 0.39 cm.
Facts: A8: the predicted sag (-0.6 cm) has the sign and size of the measured shift (-1.25 / -0.52, mean -0.9). A4: predicted ~0; measured +0.4 ... +0.5 is of the size of the rom flight-to-flight spread (0.39) -> not explained by the net, not shown to be noise either (2 flights per variant). RMS decomposition A8 r0: both RMS 1.53 = mean -1.11, std 1.05; rom RMS 0.96 = mean +0.14, std 0.95: the RMS increase is the mean shift (std 1.05 vs 0.95). A4 r0: both std 2.09 vs rom 2.44 (-14 %); A4 r1: 2.37 vs 2.41 (-2 %).

## Why no height gain over rom (facts only)
1. The net acted in the A8 flights (slope 0.97 / 0.88) and, with the replay, removes 0.23 m/s^2 of z force in the zone in A8 (0.13 in A4).
2. That offset equals the label's thrust-model bias (label without a drone above +0.26 ... +0.36), not extra downwash: the ROM already matches label - bias within 0.1-0.2.
3. Through the z loop that offset gives a predicted -0.6 cm sag in the A8 zone (measured -0.5 ... -1.25 cm), and the loop's integrator removes it only after the zone (outside-zone shift +0.2 ... +0.4 cm); the zone RMS rise in A8 is this mean shift. In A4 the predicted effect is ~0 and the measured +0.4 ... +0.5 cm is not explained; its height RMS is 2.1-2.5 vs rom 2.6-2.7.
4. Offline the net's z RMSE gain vs the ROM (-21 ... -33 % A8/A4) is measured against this biased label: ROM - label bias in the zone is -0.19 ... -0.23, ROM + net - label +0.02 ... +0.05.
Not found: the cause of the constant replay-vs-log thrust offset (+0.010 ... +0.026 N), the real peer timing on the radio, a direct onboard log of the net output, a peer-position source comparison (`locsrv` instead of the other drone's estimate: option in replay_nn.py, not run).
