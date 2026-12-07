# Round 0 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **9.03 cm**; keep-best: round 0 (9.03 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 3.43 | yes |
| A8 | A8.csv | 1 | ok | False | False | 5.77 | yes |
| A4 | A4.csv | 1 | ok | False | False | 9.41 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 12.07 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 11.34 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.3406, -0.3953]
theta flown (factor to the default gains): {'kp_xy': 1.0, 'kv_xy': 1.0, 'ki_xy': 1.0, 'kp_z': 1.0, 'kv_z': 1.0, 'ki_z': 1.0}
theta of the next round (factor to this round): {'kp_xy': 1.1, 'kv_xy': 0.9, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.1}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 41, 'kv_xy': 40, 'ki_xy': 41, 'kp_z': 40, 'kv_z': 40, 'ki_z': 27}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 4.73 cm, best flown set 5.21 cm (37 s)
  A1      new: 0.7 cm | 1.3 cm                      best: 1.1 cm | 1.5 cm
  A8      new: 3.0 cm | 3.1 cm                      best: 3.2 cm | 3.4 cm
  CIRCLE  new: 7.2 cm | 7.0 cm                      best: 7.8 cm | 7.6 cm
  FIG8    new: 6.9 cm | 6.8 cm                      best: 7.4 cm | 7.2 cm
  A4      new: 5.7 cm | 5.5 cm                      best: 6.6 cm | 6.2 cm
```

Desk time of this command: 3163 s (ingest 3 s, fit 1554 s, tune 1557 s).
