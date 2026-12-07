# Round 0 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **8.97 cm**; keep-best: round 0 (8.97 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 3.47 | yes |
| A8 | A8.csv | 1 | ok | False | False | 5.28 | yes |
| A4 | A4.csv | 1 | ok | False | False | 9.36 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 12.21 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 11.22 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.1654, -0.2426]
theta flown (factor to the default gains): {'kp_xy': 1.0, 'kv_xy': 1.0, 'ki_xy': 1.0, 'kp_z': 1.0, 'kv_z': 1.0, 'ki_z': 1.0}
theta of the next round (factor to this round): {'kp_xy': 1.1, 'kv_xy': 0.9, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.0973}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 41, 'kv_xy': 40, 'ki_xy': 41, 'kp_z': 41, 'kv_z': 39, 'ki_z': 22}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 4.97 cm, best flown set 5.50 cm (37 s)
  A1      new: 0.9 cm | 1.4 cm                      best: 1.4 cm | 1.9 cm
  A8      new: 2.8 cm | 3.0 cm                      best: 3.0 cm | 3.3 cm
  CIRCLE  new: 7.2 cm | 7.0 cm                      best: 7.8 cm | 7.6 cm
  FIG8    new: 6.9 cm | 6.8 cm                      best: 7.4 cm | 7.2 cm
  A4      new: 7.0 cm | 6.6 cm                      best: 8.1 cm | 7.3 cm
```

Desk time of this command: 3470 s (ingest 3 s, fit 1658 s, tune 1761 s).
