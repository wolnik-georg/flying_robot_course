# Round 7 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **6.20 cm**; keep-best: round 1 (8.49 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 4.82 | yes |
| A8 | A8.csv | 1 | ok | False | False | 3.54 | yes |
| A4 | A4.csv | 1 | ok | False | False | 4.74 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 8.07 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 8.29 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.264, -0.8972]
theta flown (factor to the default gains): {'kp_xy': 1.3365, 'kv_xy': 0.6041, 'ki_xy': 1.9487, 'kp_z': 1.9487, 'kv_z': 1.9487, 'ki_z': 1.6039}
theta of the next round (factor to this round): {'kp_xy': 1.1, 'kv_xy': 1.1, 'ki_xy': 1.1, 'kp_z': 1.0685, 'kv_z': 1.1, 'ki_z': 1.1}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 36, 'kv_xy': 40, 'ki_xy': 41, 'kp_z': 0, 'kv_z': 36, 'ki_z': 24}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 2.97 cm, best flown set 4.86 cm (44 s)
  A1      new: 0.7 cm | 1.2 cm                      best: 2.8 cm | 3.0 cm
  A8      new: 1.8 cm | 2.0 cm                      best: 3.1 cm | 3.4 cm
  CIRCLE  new: 4.9 cm | 4.7 cm                      best: 7.2 cm | 7.0 cm
  FIG8    new: 4.9 cm | 4.8 cm                      best: 6.9 cm | 6.7 cm
  A4      new: 2.1 cm | 2.6 cm                      best: 4.2 cm | 4.3 cm
```

Desk time of this command: 3064 s (ingest 2 s, fit 1366 s, tune 1648 s).
