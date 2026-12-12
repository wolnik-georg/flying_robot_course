# Round 4 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **6.93 cm**; keep-best: round 1 (8.49 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 3.92 | yes |
| A8 | A8.csv | 1 | ok | False | False | 4.79 | yes |
| A4 | A4.csv | 1 | ok | False | False | 6.42 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 8.87 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 9.05 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.1711, -0.9569]
theta flown (factor to the default gains): {'kp_xy': 1.4641, 'kv_xy': 0.6561, 'ki_xy': 1.4641, 'kp_z': 1.4641, 'kv_z': 1.4641, 'ki_z': 1.4641}
theta of the next round (factor to this round): {'kp_xy': 0.9425, 'kv_xy': 0.9, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.1}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 0, 'kv_xy': 40, 'ki_xy': 41, 'kp_z': 41, 'kv_z': 41, 'ki_z': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.35 cm, best flown set 4.44 cm (33 s)
  A1      new: 0.7 cm | 1.4 cm                      best: 1.2 cm | 1.8 cm
  A8      new: 2.1 cm | 2.3 cm                      best: 2.9 cm | 3.0 cm
  CIRCLE  new: 5.5 cm | 5.3 cm                      best: 7.2 cm | 7.0 cm
  FIG8    new: 5.4 cm | 5.3 cm                      best: 6.9 cm | 6.8 cm
  A4      new: 2.5 cm | 3.0 cm                      best: 3.7 cm | 3.8 cm
```

Desk time of this command: 2830 s (ingest 2 s, fit 1353 s, tune 1438 s).
