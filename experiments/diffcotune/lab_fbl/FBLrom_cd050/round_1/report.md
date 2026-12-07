# Round 1 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **8.49 cm**; keep-best: round 1 (8.49 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 3.30 | yes |
| A8 | A8.csv | 1 | ok | False | False | 4.67 | yes |
| A4 | A4.csv | 1 | ok | False | False | 8.61 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 11.23 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 11.28 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.2503, -0.7848]
theta flown (factor to the default gains): {'kp_xy': 1.1, 'kv_xy': 0.9, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.1}
theta of the next round (factor to this round): {'kp_xy': 1.1, 'kv_xy': 0.9, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.1}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 41, 'kv_xy': 40, 'ki_xy': 41, 'kp_z': 41, 'kv_z': 41, 'ki_z': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 4.14 cm, best flown set 4.48 cm (36 s)
  A1      new: 0.8 cm | 1.5 cm                      best: 0.9 cm | 1.6 cm
  A8      new: 2.7 cm | 2.9 cm                      best: 2.9 cm | 3.1 cm
  CIRCLE  new: 6.7 cm | 6.5 cm                      best: 7.2 cm | 7.0 cm
  FIG8    new: 6.5 cm | 6.3 cm                      best: 6.9 cm | 6.8 cm
  A4      new: 3.6 cm | 3.9 cm                      best: 4.1 cm | 4.2 cm
```

Desk time of this command: 3117 s (ingest 3 s, fit 1508 s, tune 1567 s).
