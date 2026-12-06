# Round 2 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **7.96 cm**; keep-best: round 1 (9.08 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 3.09 | yes |
| A8 | A8.csv | 1 | ok | False | False | 5.71 | yes |
| A4 | A4.csv | 1 | ok | False | False | 8.17 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 10.43 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 9.94 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.0404, -1.1725]
theta flown (factor to the default gains): {'kp_xy': 1.21, 'kv_xy': 0.81, 'ki_xy': 1.21, 'kp_z': 1.21, 'kv_z': 1.21, 'ki_z': 1.21}
theta of the next round (factor to this round): {'kp_xy': 1.1, 'kv_xy': 0.9, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.1}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 41, 'kv_xy': 40, 'ki_xy': 41, 'kp_z': 41, 'kv_z': 41, 'ki_z': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.96 cm, best flown set 4.58 cm (49 s)
  A1      new: 0.8 cm | 1.6 cm                      best: 1.0 cm | 1.7 cm
  A8      new: 3.1 cm | 3.3 cm                      best: 3.7 cm | 3.8 cm
  CIRCLE  new: 6.2 cm | 6.1 cm                      best: 7.2 cm | 7.0 cm
  FIG8    new: 6.1 cm | 5.9 cm                      best: 6.9 cm | 6.8 cm
  A4      new: 2.9 cm | 3.6 cm                      best: 3.6 cm | 4.1 cm
```

Desk time of this command: 3562 s (ingest 2 s, fit 1431 s, tune 2073 s).
