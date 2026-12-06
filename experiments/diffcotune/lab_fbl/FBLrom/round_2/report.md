# Round 2 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **7.81 cm**; keep-best: round 2 (7.81 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 3.19 | yes |
| A8 | A8.csv | 1 | ok | False | False | 5.03 | yes |
| A4 | A4.csv | 1 | ok | False | False | 7.29 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 10.42 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 10.37 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.5118, -0.2916]
theta flown (factor to the default gains): {'kp_xy': 1.21, 'kv_xy': 0.9054, 'ki_xy': 1.21, 'kp_z': 1.21, 'kv_z': 1.21, 'ki_z': 0.9461}
theta of the next round (factor to this round): {'kp_xy': 1.1, 'kv_xy': 1.0414, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 0.9128}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 41, 'kv_xy': 0, 'ki_xy': 41, 'kp_z': 37, 'kv_z': 38, 'ki_z': 0}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 4.76 cm, best flown set 5.32 cm (36 s)
  A1      new: 1.4 cm | 1.5 cm                      best: 2.9 cm | 2.6 cm
  A8      new: 3.3 cm | 3.5 cm                      best: 3.7 cm | 3.9 cm
  CIRCLE  new: 6.7 cm | 6.4 cm                      best: 6.9 cm | 6.7 cm
  FIG8    new: 6.3 cm | 6.2 cm                      best: 6.6 cm | 6.4 cm
  A4      new: 6.3 cm | 6.1 cm                      best: 7.1 cm | 6.6 cm
```

Desk time of this command: 7199 s (ingest 2 s, fit 5586 s, tune 1569 s).
