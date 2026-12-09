# Round 3 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **7.52 cm**; keep-best: round 1 (8.49 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 3.39 | yes |
| A8 | A8.csv | 1 | ok | False | False | 4.90 | yes |
| A4 | A4.csv | 1 | ok | False | False | 6.43 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 10.36 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 9.91 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.7398, -1.3049]
theta flown (factor to the default gains): {'kp_xy': 1.331, 'kv_xy': 0.729, 'ki_xy': 1.331, 'kp_z': 1.331, 'kv_z': 1.331, 'ki_z': 1.331}
theta of the next round (factor to this round): {'kp_xy': 1.1, 'kv_xy': 0.9, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.1}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 41, 'kv_xy': 40, 'ki_xy': 41, 'kp_z': 41, 'kv_z': 41, 'ki_z': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.61 cm, best flown set 4.36 cm (33 s)
  A1      new: 0.8 cm | 1.7 cm                      best: 0.8 cm | 1.7 cm
  A8      new: 2.5 cm | 2.7 cm                      best: 3.1 cm | 3.3 cm
  CIRCLE  new: 5.9 cm | 5.7 cm                      best: 7.3 cm | 7.0 cm
  FIG8    new: 5.7 cm | 5.6 cm                      best: 7.0 cm | 6.8 cm
  A4      new: 2.5 cm | 3.0 cm                      best: 3.0 cm | 3.5 cm
```

Desk time of this command: 7552 s (ingest 3 s, fit 6054 s, tune 1459 s).
