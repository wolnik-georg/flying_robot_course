# Round 5 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **6.73 cm**; keep-best: round 1 (8.49 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 2 | ok | False | False | 4.43 | yes |
| A8 | A8.csv | 1 | ok | False | False | 4.80 | yes |
| A4 | A4.csv | 1 | ok | False | False | 5.61 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 8.70 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 8.78 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.403, -0.7844]
theta flown (factor to the default gains): {'kp_xy': 1.3799, 'kv_xy': 0.5905, 'ki_xy': 1.6105, 'kp_z': 1.6105, 'kv_z': 1.6105, 'ki_z': 1.6105}
theta of the next round (factor to this round): {'kp_xy': 1.0762, 'kv_xy': 1.1, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.0716}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 0, 'kv_xy': 41, 'ki_xy': 38, 'kp_z': 15, 'kv_z': 19, 'ki_z': 15}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.67 cm, best flown set 5.18 cm (32 s)
  A1      new: 2.1 cm | 3.0 cm                      best: 3.2 cm | 3.4 cm
  A8      new: 2.3 cm | 2.5 cm                      best: 3.6 cm | 3.7 cm
  CIRCLE  new: 5.4 cm | 5.2 cm                      best: 7.2 cm | 7.0 cm
  FIG8    new: 5.3 cm | 5.1 cm                      best: 6.8 cm | 6.7 cm
  A4      new: 2.7 cm | 3.2 cm                      best: 5.0 cm | 5.2 cm
```

Desk time of this command: 2840 s (ingest 2 s, fit 1377 s, tune 1424 s).
