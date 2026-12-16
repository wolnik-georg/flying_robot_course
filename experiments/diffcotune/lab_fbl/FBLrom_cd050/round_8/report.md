# Round 8 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **5.78 cm**; keep-best: round 1 (8.49 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 4.11 | yes |
| A8 | A8.csv | 1 | ok | False | False | 3.31 | yes |
| A4 | A4.csv | 1 | ok | False | False | 4.69 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 7.83 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 7.47 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.0491, -1.1011]
theta flown (factor to the default gains): {'kp_xy': 1.4701, 'kv_xy': 0.6646, 'ki_xy': 2.1436, 'kp_z': 2.0822, 'kv_z': 2.1436, 'ki_z': 1.7643}
theta of the next round (factor to this round): {'kp_xy': 0.9, 'kv_xy': 0.9, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.1}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 40, 'kv_xy': 40, 'ki_xy': 41, 'kp_z': 41, 'kv_z': 41, 'ki_z': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 2.64 cm, best flown set 4.43 cm (32 s)
  A1      new: 0.5 cm | 1.0 cm                      best: 1.6 cm | 2.0 cm
  A8      new: 1.5 cm | 1.6 cm                      best: 2.8 cm | 3.0 cm
  CIRCLE  new: 4.4 cm | 4.3 cm                      best: 7.2 cm | 7.0 cm
  FIG8    new: 4.6 cm | 4.5 cm                      best: 6.9 cm | 6.8 cm
  A4      new: 1.8 cm | 2.1 cm                      best: 3.4 cm | 3.5 cm
```

Desk time of this command: 2808 s (ingest 2 s, fit 1355 s, tune 1414 s).
