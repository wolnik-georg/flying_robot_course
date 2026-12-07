# Round 4 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **7.22 cm**; keep-best: round 3 (7.25 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 4.64 | yes |
| A8 | A8.csv | 1 | ok | False | False | 4.84 | yes |
| A4 | A4.csv | 1 | ok | False | False | 7.17 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 9.37 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 8.75 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.3129, -0.5099]
theta flown (factor to the default gains): {'kp_xy': 1.4641, 'kv_xy': 0.6761, 'ki_xy': 1.4641, 'kp_z': 1.4641, 'kv_z': 1.4641, 'ki_z': 1.4641}
theta of the next round (factor to this round): {'kp_xy': 0.9891, 'kv_xy': 1.1, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.0607, 'ki_z': 1.1}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 0, 'kv_xy': 40, 'ki_xy': 40, 'kp_z': 33, 'kv_z': 0, 'ki_z': 20}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 4.16 cm, best flown set 4.71 cm (37 s)
  A1      new: 1.4 cm | 1.9 cm                      best: 1.7 cm | 1.9 cm
  A8      new: 3.4 cm | 3.5 cm                      best: 4.0 cm | 4.1 cm
  CIRCLE  new: 5.8 cm | 5.6 cm                      best: 6.2 cm | 6.0 cm
  FIG8    new: 5.7 cm | 5.5 cm                      best: 6.0 cm | 5.9 cm
  A4      new: 4.2 cm | 4.7 cm                      best: 5.3 cm | 5.9 cm
```

Desk time of this command: 7150 s (ingest 3 s, fit 5643 s, tune 1463 s).
