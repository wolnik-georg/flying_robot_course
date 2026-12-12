# Round 6 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **6.43 cm**; keep-best: round 6 (6.43 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 2.80 | yes |
| A8 | A8.csv | 1 | ok | False | False | 4.05 | yes |
| A4 | A4.csv | 1 | ok | False | False | 6.19 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 8.12 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 8.83 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.4717, -0.4844]
theta flown (factor to the default gains): {'kp_xy': 1.593, 'kv_xy': 0.8181, 'ki_xy': 1.7716, 'kp_z': 1.7716, 'kv_z': 1.7082, 'ki_z': 1.7716}
theta of the next round (factor to this round): {'kp_xy': 1.1, 'kv_xy': 1.0936, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.1}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 41, 'kv_xy': 15, 'ki_xy': 41, 'kp_z': 41, 'kv_z': 37, 'ki_z': 40}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.83 cm, best flown set 4.13 cm (33 s)
  A1      new: 0.7 cm | 1.3 cm                      best: 1.6 cm | 1.7 cm
  A8      new: 3.3 cm | 3.4 cm                      best: 3.5 cm | 3.6 cm
  CIRCLE  new: 5.6 cm | 5.4 cm                      best: 5.7 cm | 5.5 cm
  FIG8    new: 5.4 cm | 5.3 cm                      best: 5.5 cm | 5.4 cm
  A4      new: 3.6 cm | 4.2 cm                      best: 4.1 cm | 4.7 cm
```

Desk time of this command: 2674 s (ingest 2 s, fit 1264 s, tune 1371 s).
