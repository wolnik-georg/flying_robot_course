# Round 1 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **9.11 cm**; keep-best: round 1 (9.11 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 3.77 | yes |
| A8 | A8.csv | 1 | ok | False | False | 5.40 | yes |
| A4 | A4.csv | 1 | ok | False | False | 9.91 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 11.95 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 11.44 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.1183, -0.2415]
theta flown (factor to the default gains): {'kp_xy': 1.1, 'kv_xy': 0.9522, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.049}
theta of the next round (factor to this round): {'kp_xy': 1.1, 'kv_xy': 0.9, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.1}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 41, 'kv_xy': 40, 'ki_xy': 41, 'kp_z': 40, 'kv_z': 40, 'ki_z': 37}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 4.95 cm, best flown set 5.47 cm (37 s)
  A1      new: 1.7 cm | 2.0 cm                      best: 2.3 cm | 2.8 cm
  A8      new: 3.0 cm | 3.6 cm                      best: 3.3 cm | 3.4 cm
  CIRCLE  new: 6.8 cm | 6.6 cm                      best: 7.3 cm | 7.1 cm
  FIG8    new: 6.5 cm | 6.4 cm                      best: 7.0 cm | 6.8 cm
  A4      new: 6.5 cm | 6.3 cm                      best: 7.6 cm | 7.0 cm
```

Desk time of this command: 3265 s (ingest 3 s, fit 1539 s, tune 1681 s).
