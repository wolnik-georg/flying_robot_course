# Round 3 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **7.30 cm**; keep-best: round 0 (8.97 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 3.70 | yes |
| A8 | A8.csv | 1 | ok | False | False | 4.97 | yes |
| A4 | A4.csv | 1 | ok | False | False | 6.75 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 9.50 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 9.61 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.2751, -1.0528]
theta flown (factor to the default gains): {'kp_xy': 1.331, 'kv_xy': 0.729, 'ki_xy': 1.331, 'kp_z': 1.331, 'kv_z': 1.331, 'ki_z': 1.3277}
theta of the next round (factor to this round): {'kp_xy': 1.1, 'kv_xy': 0.9, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.0974}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 41, 'kv_xy': 40, 'ki_xy': 41, 'kp_z': 41, 'kv_z': 41, 'ki_z': 22}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.59 cm, best flown set 5.09 cm (33 s)
  A1      new: 1.1 cm | 1.6 cm                      best: 2.9 cm | 3.0 cm
  A8      new: 2.2 cm | 2.5 cm                      best: 3.0 cm | 3.3 cm
  CIRCLE  new: 5.9 cm | 5.7 cm                      best: 7.8 cm | 7.6 cm
  FIG8    new: 5.6 cm | 5.5 cm                      best: 7.3 cm | 7.1 cm
  A4      new: 2.7 cm | 3.1 cm                      best: 4.5 cm | 4.4 cm
```

Desk time of this command: 3051 s (ingest 3 s, fit 1485 s, tune 1526 s).
