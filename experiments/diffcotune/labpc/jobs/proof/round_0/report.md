# Round 0 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **9.25 cm**; keep-best: round 0 (9.25 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 3.32 | yes |
| A8 | A8.csv | 1 | ok | False | False | 6.06 | yes |
| A4 | A4.csv | 1 | ok | False | False | 10.53 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 12.35 | yes |
| FIG8 | FIG8.csv | 2 | ok | False | False | 10.82 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.2523, -0.4397]
theta flown (factor to the default gains): {'kp_xy': 1.0, 'kv_xy': 1.0, 'ki_xy': 1.0, 'kp_z': 1.0, 'kv_z': 1.0, 'ki_z': 1.0}
theta of the next round (factor to this round): {'kp_xy': 1.1, 'kv_xy': 0.9, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.1}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 41, 'kv_xy': 40, 'ki_xy': 41, 'kp_z': 41, 'kv_z': 41, 'ki_z': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 4.80 cm, best flown set 5.32 cm (33 s)
  A1      new: 0.9 cm | 1.3 cm                      best: 1.2 cm | 1.9 cm
  A8      new: 3.0 cm | 3.2 cm                      best: 3.3 cm | 3.5 cm
  CIRCLE  new: 7.2 cm | 7.0 cm                      best: 7.8 cm | 7.6 cm
  FIG8    new: 6.9 cm | 6.8 cm                      best: 7.4 cm | 7.2 cm
  A4      new: 5.8 cm | 5.7 cm                      best: 6.8 cm | 6.5 cm
```

Desk time of this command: 4801 s (ingest 2 s, fit 3353 s, tune 1405 s).
