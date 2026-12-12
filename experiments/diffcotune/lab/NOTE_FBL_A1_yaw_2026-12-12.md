# FBL: yaw drift in A1 raises the attitude cost (lab agent, 12 Dec 2026)

**Finding:** in A1 (cf5 hovers under cf_second) the FBL variants turn away in yaw, up to 21 deg. This yaw error, not only the pitch rocking, drives the attitude cost and decides several keep-best results. Report only: no rule, gain or code was changed.

## Evidence
* The motion capture shows the same yaw as the onboard estimator (both r5, every 2 s: 2, 10, 15, 18, 20, 20, 18, 16 deg in both), so the turn is real.
* S0-S3 (round 9, A1) hold the mean yaw within 0.2 deg.
* None of the six tuned FBL gains (kp_xy, kv_xy, ki_xy, kp_z, kv_z, ki_z) controls yaw. Yaw is held by the stock yaw PID (inner 1).
* The tuning simulator does not predict the attitude error: both r4 gains, total cost 0.0020 in the tuning simulator, 0.0095 in the real flights.

## All rounds
Cost = position part + attitude part (mean of the 5 flights). Yaw and tilt: A1 only, from 2 s after the scenario start. "A1 yaw part" = mean of 1 - cos(yaw) in A1, divided by 5 = its share of the total cost. Rounds base 6, rom 5, both 5: computed with the ingest of round.py, desk step still pending.

| Variant | Round | RMS cm | Pos cost | Att cost | Total cost | A1 yaw mean deg | A1 yaw max deg | A1 tilt rms deg | A1 yaw part | Total without A1 yaw part |
|---|---|---|---|---|---|---|---|---|---|---|
| base | 0 | 9.25 | 0.00856 | 0.00114 | 0.00970 | 3.0 | 5.7 | 3.7 | 0.00033 | 0.00937 |
| base | 1 | 9.08 | 0.00825 | 0.00096 | 0.00921 | 2.5 | 3.9 | 3.1 | 0.00021 | 0.00900 |
| base | 2 | 7.96 | 0.00633 | 0.00412 | 0.01045 | 8.2 | 12.5 | 6.2 | 0.00239 | 0.00806 |
| base | 3 | 7.25 | 0.00525 | 0.00348 | 0.00873 | 7.9 | 10.3 | 5.7 | 0.00196 | 0.00677 |
| base | 4 | 7.22 | 0.00522 | 0.00882 | 0.01404 | 12.1 | 17.5 | 10.5 | 0.00507 | 0.00897 |
| base | 5 | 6.77 | 0.00458 | 0.00655 | 0.01114 | 12.4 | 16.8 | 6.2 | 0.00478 | 0.00636 |
| base | 6 | 6.43 | 0.00413 | 0.00361 | 0.00774 | 8.3 | 10.7 | 5.6 | 0.00215 | 0.00559 |
| rom | 0 | 9.03 | 0.00816 | 0.00153 | 0.00969 | 4.2 | 6.2 | 3.9 | 0.00060 | 0.00909 |
| rom | 1 | 8.49 | 0.00720 | 0.00173 | 0.00893 | 3.4 | 6.6 | 5.1 | 0.00044 | 0.00849 |
| rom | 2 | 7.84 | 0.00615 | 0.00279 | 0.00894 | 4.2 | 8.0 | 7.3 | 0.00070 | 0.00824 |
| rom | 3 | 7.52 | 0.00565 | 0.00364 | 0.00929 | 7.7 | 10.5 | 6.4 | 0.00190 | 0.00739 |
| rom | 4 | 6.93 | 0.00480 | 0.00422 | 0.00902 | 8.5 | 10.4 | 7.1 | 0.00220 | 0.00682 |
| rom | 5 | 6.74 | 0.00454 | 0.00635 | 0.01088 | 9.9 | 14.6 | 8.7 | 0.00346 | 0.00742 |
| both | 0 | 8.97 | 0.00805 | 0.00063 | 0.00867 | 0.5 | 1.7 | 1.7 | 0.00002 | 0.00865 |
| both | 1 | 8.56 | 0.00733 | 0.00139 | 0.00872 | 1.9 | 4.2 | 5.2 | 0.00015 | 0.00857 |
| both | 2 | 8.06 | 0.00649 | 0.00304 | 0.00953 | 7.7 | 9.2 | 4.8 | 0.00184 | 0.00769 |
| both | 3 | 7.30 | 0.00533 | 0.00631 | 0.01164 | 10.9 | 13.4 | 8.2 | 0.00370 | 0.00794 |
| both | 4 | 6.92 | 0.00480 | 0.00467 | 0.00946 | 8.6 | 11.8 | 7.5 | 0.00233 | 0.00713 |
| both | 5 | 6.42 | 0.00412 | 0.01165 | 0.01577 | 17.0 | 21.4 | 8.1 | 0.00900 | 0.00677 |

## Reading
* Keep-best by the rule (total cost): base r6 (new, 0.00774; before r3 0.00873), rom r1 (0.00893), both r0 (0.00867).
* What-if without the A1 yaw part (NOT the rule, only to show the size of the effect): base r6, rom r4, both r5 would be lowest.
* Pitch rocking in A1 is there as well: about 1 Hz, pitch std 4.0 deg (rom r0) to 8.6 deg (rom r5). The oscillation detector looks at 2-6 Hz and did not flag it.

## Not known
* The cause of the yaw turn (for example yaw torque from the downwash, the fixed yaw PID, the rotor-speed balance). Not investigated.
* Whether the yaw drift grows because of the gains: it is larger in the later rounds, but not in every step (base r5 to r6 and both r3 to r4 went down), and there is only one A1 flight per round.
