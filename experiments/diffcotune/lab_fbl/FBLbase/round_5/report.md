# Round 5 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **6.77 cm**; keep-best: round 3 (7.25 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 3.42 | yes |
| A8 | A8.csv | 1 | ok | False | False | 4.85 | yes |
| A4 | A4.csv | 1 | ok | False | False | 5.51 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 9.31 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 8.77 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.3246, -0.3928]
theta flown (factor to the default gains): {'kp_xy': 1.4481, 'kv_xy': 0.7437, 'ki_xy': 1.6105, 'kp_z': 1.6105, 'kv_z': 1.5529, 'ki_z': 1.6105}
theta of the next round (factor to this round): {'kp_xy': 1.1, 'kv_xy': 1.1, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.1}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 41, 'kv_xy': 39, 'ki_xy': 41, 'kp_z': 41, 'kv_z': 40, 'ki_z': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.99 cm, best flown set 5.04 cm (32 s)
  A1      new: 1.0 cm | 1.4 cm                      best: 2.9 cm | 2.8 cm
  A8      new: 3.3 cm | 3.4 cm                      best: 4.1 cm | 4.2 cm
  CIRCLE  new: 5.7 cm | 5.5 cm                      best: 6.2 cm | 6.0 cm
  FIG8    new: 5.5 cm | 5.4 cm                      best: 6.0 cm | 5.9 cm
  A4      new: 4.1 cm | 4.6 cm                      best: 6.0 cm | 6.3 cm
```

Desk time of this command: 2635 s (ingest 3 s, fit 1254 s, tune 1343 s).
