# Round 4 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **6.92 cm**; keep-best: round 0 (8.97 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 3.65 | yes |
| A8 | A8.csv | 1 | ok | False | False | 4.12 | yes |
| A4 | A4.csv | 1 | ok | False | False | 6.66 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 9.33 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 8.83 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.1449, -0.6731]
theta flown (factor to the default gains): {'kp_xy': 1.4641, 'kv_xy': 0.6561, 'ki_xy': 1.4641, 'kp_z': 1.4641, 'kv_z': 1.4641, 'ki_z': 1.4571}
theta of the next round (factor to this round): {'kp_xy': 1.0471, 'kv_xy': 0.9736, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.1}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 0, 'kv_xy': 0, 'ki_xy': 41, 'kp_z': 41, 'kv_z': 41, 'ki_z': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.68 cm, best flown set 5.30 cm (32 s)
  A1      new: 2.0 cm | 2.2 cm                      best: 2.7 cm | 3.1 cm
  A8      new: 2.2 cm | 2.4 cm                      best: 3.1 cm | 3.2 cm
  CIRCLE  new: 5.6 cm | 5.4 cm                      best: 7.8 cm | 7.6 cm
  FIG8    new: 5.4 cm | 5.3 cm                      best: 7.3 cm | 7.2 cm
  A4      new: 3.0 cm | 3.3 cm                      best: 5.7 cm | 5.3 cm
```

Desk time of this command: 2972 s (ingest 2 s, fit 1437 s, tune 1497 s).
