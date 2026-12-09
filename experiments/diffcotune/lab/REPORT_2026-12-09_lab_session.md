# Lab session 2026-12-09: auto-tuning report (lab agent, laptop)

Rounds 0-9 per controller (10 rounds, round 0 = start gains). Real = mean of the 5 tuning flights (A1, A8, A4, CIRCLE, FIG8), one flight each, uSD only. RMS = pooled 3-D RMS (cm) as logged by the desk step; z = z RMS (cm); cost = position part + attitude part (keep-best by total cost). Predicted = desk preview of that round's gains (new set / best flown set). Naming: **rom** and **both** are the restarted runs (C_D 0.50, both with the retrained net; folders `FBLrom_cd050`, `FBLboth_cd050_nnr01`); the old runs are "pre-refit".

## S controllers: all finished (rounds 0-9)
| Controller | Best round | Real RMS | z | Cost (pos + att) | Round 0 RMS / cost |
|---|---|---|---|---|---|
| S0 | r9 | 3.22 | 1.35 | 0.00166 (0.00104 + 0.00063) | 10.53 / 0.03913 |
| S1 | r2 | 2.27 | 1.37 | 0.00188 (0.00052 + 0.00136) | 3.29 / 0.00343 |
| S2 | r9 | 3.46 | 1.00 | 0.00643 (0.00120 + 0.00523) | 9.92 / 0.04489 |
| S3 | r8 | 1.92 | 1.10 | 0.00161 (0.00037 + 0.00124) | 3.48 / 0.00539 |
Today's last rounds (r9): S0 3.22 cm / 0.00166 (new best), S2 3.46 / 0.00643 (new best), S3 1.95 / 0.00206 (best stays r8). S1 r9 (flown 7 Dec) 2.15 / 0.00252, best stays r2.

## FBL, per round
| Variant | Round | Real RMS | z | Cost | pos | att | Predicted | Keep-best |
|---|---|---|---|---|---|---|---|---|
| base | 0 | 9.25 | 2.89 | 0.00970 | 0.00856 | 0.00114 | - | r0 |
| base | 1 | 9.08 | 2.24 | 0.00921 | 0.00825 | 0.00096 | 4.80 / 5.32 | r1 |
| base | 2 | 7.96 | 2.27 | 0.01045 | 0.00633 | 0.00412 | 4.19 / 4.53 | r1 |
| base | 3 | 7.25 | 1.94 | **0.00873** | 0.00525 | 0.00348 | 3.96 / 4.58 | **r3** |
| base | 4 | 7.22 | 1.93 | 0.01404 | 0.00522 | 0.00882 | 4.03 / 4.30 | r3 |
| base | 5 | 6.77 | 1.64 | 0.01114 | 0.00458 | 0.00655 | 4.16 / 4.71 | r3 |
| rom | 0 | 9.03 | 1.50 | 0.00969 | 0.00816 | 0.00153 | - | r0 |
| rom | 1 | 8.49 | 1.27 | **0.00893** | 0.00720 | 0.00173 | 4.73 / 5.21 | **r1** |
| rom | 2 | 7.84 | 1.34 | 0.00894 | 0.00615 | 0.00279 | 4.14 / 4.48 | r1 |
| rom | 3 | 7.52 | 1.46 | 0.00929 | 0.00565 | 0.00364 | 3.86 / 4.43 | r1 |
| both | 0 | 8.97 | 1.37 | **0.00867** | 0.00805 | 0.00063 | - | **r0** |
| both | 1 | 8.56 | 1.82 | 0.00872 | 0.00733 | 0.00139 | 4.97 / 5.50 | r0 |
| both | 2 | 8.06 | 1.51 | 0.00953 | 0.00649 | 0.00304 | 4.22 / 5.00 | r0 |
| both | 3 | 7.30 | 1.45 | 0.01164 | 0.00533 | 0.00631 | 3.82 / 5.07 | r0 |

## FBL, per scenario (real 3-D RMS, cm)
| Variant | Round | A1 | A8 | A4 | CIRCLE | FIG8 |
|---|---|---|---|---|---|---|
| base | 0 | 3.32 | 6.06 | 10.53 | 12.35 | 10.82 |
| base | 3 | 3.06 | 5.41 | 5.86 | 9.74 | 9.73 |
| base | 5 | 3.42 | 4.85 | 5.51 | 9.31 | 8.77 |
| rom | 0 | 3.43 | 5.77 | 9.41 | 12.07 | 11.34 |
| rom | 3 | 3.39 | 4.90 | 6.43 | 10.36 | 9.91 |
| both | 0 | 3.47 | 5.28 | 9.36 | 12.21 | 11.22 |
| both | 3 | 3.70 | 4.97 | 6.75 | 9.50 | 9.61 |

Mean over rounds 0-3 per scenario: base 3.42 / 5.97 / 8.52 / 10.94 / 10.50; rom 3.60 / 5.13 / 7.62 / 11.14 / 10.72; both 3.73 / 5.15 / 7.97 / 11.03 / 10.58. Difference to base (rom, both): A1 +0.18, +0.31; A8 -0.84, -0.83; A4 -0.90, -0.55; CIRCLE +0.20, +0.09; FIG8 +0.22, +0.08.

## Reading
* All three variants lower the RMS about 25-30% from round 0 (9.3 / 9.0 / 9.0 cm to 6.8 base r5 / 7.5 rom r3 / 7.3 both r3), mostly in A4, CIRCLE, FIG8, while the attitude part of the cost rises: total cost does not improve beyond the early rounds (best base r3, rom r1, both r0).
* The only reproducible variant effect so far is in the downwash scenarios A8 and A4 (rom and both 0.5-0.9 cm below base, averaged over rounds 0-3); A1, CIRCLE and FIG8 show no difference. At round 3 alone the sign flips in A4 and CIRCLE, so the effect is within noise. rom and both are indistinguishable. z is lower for rom and both (1.3-1.8 cm) than for base (1.6-2.9 cm).
* The preview (3.6-5.5 cm) is far more optimistic than the real flights (6.8-9 cm) for all FBL variants.
* Merge residual offsets between cf5 and cf_second were flagged "larger than expected" in every two-drone flight today (up to +-2000 ms, the search window edge); gates pass, cause not investigated.

## Next gains to fly (all previews passed, pushed)
| Variant | Next round | Gains sha | Predicted (new / best flown) |
|---|---|---|---|
| rom | 4 | f82fb5e7 | 3.61 / 4.36 |
| both | 4 | b4ebe25e | 3.59 / 5.09 |
| base | 6 | bc33b522 | 3.99 / 5.04 |

## Process notes
* Desk steps ran one at a time. Measured: cgroup peak 12.9-14.4 GB (anon 12.6-14.2 GB), 23-24 processes, wall 44 min (alone, free memory) to 83-291 min (tight memory, one lid-close suspend of 78 min).
* Lab notes: first A1 (17:09) and one A8 (17:27) and one FIG8 start (thesis64, thesis70) were aborted or never took off, not used; thesis80 short solo attempt not used; S3 had two FIG8 flights (both pass the gate, first used).
