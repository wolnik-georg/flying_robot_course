# Round 1 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **8.80 cm**; keep-best: round 0 (8.79 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 3.48 | yes |
| A8 | A8.csv | 1 | ok | False | False | 5.62 | yes |
| A4 | A4.csv | 1 | ok | False | False | 9.22 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 11.72 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 11.02 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.4028, -0.3366]
theta flown (factor to the default gains): {'kp_xy': 1.1, 'kv_xy': 0.9, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 0.9}
theta of the next round (factor to this round): {'kp_xy': 1.1, 'kv_xy': 1.006, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.0512}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 41, 'kv_xy': 0, 'ki_xy': 41, 'kp_z': 38, 'kv_z': 41, 'ki_z': 0}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 5.25 cm, best flown set 6.36 cm (36 s)
  A1      new: 2.1 cm | 3.0 cm                      best: 4.1 cm | 4.6 cm
  A8      new: 3.6 cm | 3.9 cm                      best: 4.3 cm | 4.4 cm
  CIRCLE  new: 6.9 cm | 6.7 cm                      best: 7.8 cm | 7.5 cm
  FIG8    new: 6.6 cm | 6.4 cm                      best: 7.3 cm | 7.1 cm
  A4      new: 6.9 cm | 6.5 cm                      best: 8.6 cm | 7.9 cm
```

Desk time of this command: 2939 s (ingest 2 s, fit 1375 s, tune 1521 s).
