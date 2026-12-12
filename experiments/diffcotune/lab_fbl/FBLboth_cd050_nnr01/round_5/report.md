# Round 5 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **6.42 cm**; keep-best: round 0 (8.97 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 3.56 | yes |
| A8 | A8.csv | 1 | ok | False | False | 4.25 | yes |
| A4 | A4.csv | 1 | ok | False | False | 5.61 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 8.45 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 8.50 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.0999, -0.3225]
theta flown (factor to the default gains): {'kp_xy': 1.5331, 'kv_xy': 0.6388, 'ki_xy': 1.6105, 'kp_z': 1.6105, 'kv_z': 1.6105, 'ki_z': 1.6028}
theta of the next round (factor to this round): {'kp_xy': 0.9372, 'kv_xy': 1.1, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.0694}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 0, 'kv_xy': 35, 'ki_xy': 41, 'kp_z': 39, 'kv_z': 37, 'ki_z': 18}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.61 cm, best flown set 5.46 cm (31 s)
  A1      new: 1.5 cm | 1.9 cm                      best: 1.7 cm | 2.3 cm
  A8      new: 2.1 cm | 2.2 cm                      best: 3.0 cm | 3.2 cm
  CIRCLE  new: 5.5 cm | 5.3 cm                      best: 7.8 cm | 7.6 cm
  FIG8    new: 5.5 cm | 5.3 cm                      best: 7.3 cm | 7.2 cm
  A4      new: 3.3 cm | 3.6 cm                      best: 7.6 cm | 6.9 cm
```

Desk time of this command: 2967 s (ingest 2 s, fit 1437 s, tune 1492 s).
