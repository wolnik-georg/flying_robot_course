# Round 6 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **6.31 cm**; keep-best: round 0 (8.97 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 3.35 | yes |
| A8 | A8.csv | 1 | ok | False | False | 4.19 | yes |
| A4 | A4.csv | 1 | ok | False | False | 5.60 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 8.23 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 8.45 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.0867, -0.3678]
theta flown (factor to the default gains): {'kp_xy': 1.4368, 'kv_xy': 0.7026, 'ki_xy': 1.7716, 'kp_z': 1.7716, 'kv_z': 1.7716, 'ki_z': 1.7141}
theta of the next round (factor to this round): {'kp_xy': 1.0779, 'kv_xy': 1.1, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 0.9859}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 0, 'kv_xy': 36, 'ki_xy': 41, 'kp_z': 20, 'kv_z': 35, 'ki_z': 0}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.40 cm, best flown set 5.59 cm (33 s)
  A1      new: 1.1 cm | 1.3 cm                      best: 2.5 cm | 2.9 cm
  A8      new: 2.0 cm | 2.2 cm                      best: 3.1 cm | 3.3 cm
  CIRCLE  new: 5.3 cm | 5.2 cm                      best: 7.8 cm | 7.6 cm
  FIG8    new: 5.3 cm | 5.2 cm                      best: 7.3 cm | 7.2 cm
  A4      new: 3.0 cm | 3.3 cm                      best: 7.5 cm | 6.7 cm
```

Desk time of this command: 2995 s (ingest 2 s, fit 1446 s, tune 1510 s).
