# Round 7 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **6.05 cm**; keep-best: round 7 (6.05 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 2.97 | yes |
| A8 | A8.csv | 1 | ok | False | False | 3.51 | yes |
| A4 | A4.csv | 1 | ok | False | False | 5.47 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 8.28 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 7.95 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.0854, -0.648]
theta flown (factor to the default gains): {'kp_xy': 1.5487, 'kv_xy': 0.7729, 'ki_xy': 1.9487, 'kp_z': 1.9487, 'kv_z': 1.9487, 'ki_z': 1.69}
theta of the next round (factor to this round): {'kp_xy': 0.9614, 'kv_xy': 0.9, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.1}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 0, 'kv_xy': 40, 'ki_xy': 41, 'kp_z': 41, 'kv_z': 41, 'ki_z': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.09 cm, best flown set 3.26 cm (32 s)
  A1      new: 1.0 cm | 1.1 cm                      best: 0.6 cm | 1.2 cm
  A8      new: 1.7 cm | 1.9 cm                      best: 1.9 cm | 2.1 cm
  CIRCLE  new: 4.9 cm | 4.8 cm                      best: 5.4 cm | 5.2 cm
  FIG8    new: 5.0 cm | 4.9 cm                      best: 5.4 cm | 5.2 cm
  A4      new: 2.5 cm | 3.0 cm                      best: 2.6 cm | 3.1 cm
```

Desk time of this command: 3679 s (ingest 3 s, fit 2025 s, tune 1614 s).
