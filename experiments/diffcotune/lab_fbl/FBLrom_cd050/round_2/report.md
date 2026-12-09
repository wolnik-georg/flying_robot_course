# Round 2 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **7.84 cm**; keep-best: round 1 (8.49 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 4.27 | yes |
| A8 | A8.csv | 1 | ok | False | False | 5.20 | yes |
| A4 | A4.csv | 1 | ok | False | False | 6.04 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 10.88 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 10.35 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.5818, -0.9695]
theta flown (factor to the default gains): {'kp_xy': 1.21, 'kv_xy': 0.81, 'ki_xy': 1.21, 'kp_z': 1.21, 'kv_z': 1.21, 'ki_z': 1.21}
theta of the next round (factor to this round): {'kp_xy': 1.1, 'kv_xy': 0.9, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.1}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 41, 'kv_xy': 40, 'ki_xy': 41, 'kp_z': 41, 'kv_z': 41, 'ki_z': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.86 cm, best flown set 4.43 cm (32 s)
  A1      new: 0.7 cm | 1.6 cm                      best: 0.8 cm | 1.6 cm
  A8      new: 2.6 cm | 2.8 cm                      best: 3.0 cm | 3.2 cm
  CIRCLE  new: 6.3 cm | 6.1 cm                      best: 7.3 cm | 7.0 cm
  FIG8    new: 6.1 cm | 6.0 cm                      best: 7.0 cm | 6.8 cm
  A4      new: 2.9 cm | 3.5 cm                      best: 3.6 cm | 4.0 cm
```

Desk time of this command: 2822 s (ingest 2 s, fit 1351 s, tune 1433 s).
