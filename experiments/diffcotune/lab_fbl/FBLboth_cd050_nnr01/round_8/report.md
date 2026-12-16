# Round 8 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **5.60 cm**; keep-best: round 7 (6.05 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 3.66 | yes |
| A8 | A8.csv | 1 | ok | False | False | 2.93 | yes |
| A4 | A4.csv | 1 | ok | False | False | 4.81 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 7.19 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 7.77 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.3608, -0.7243]
theta flown (factor to the default gains): {'kp_xy': 1.4888, 'kv_xy': 0.6956, 'ki_xy': 2.1436, 'kp_z': 2.1436, 'kv_z': 2.1436, 'ki_z': 1.8589}
theta of the next round (factor to this round): {'kp_xy': 1.0641, 'kv_xy': 1.095, 'ki_xy': 0.933, 'kp_z': 0.9209, 'kv_z': 1.0773, 'ki_z': 0.9335}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 0, 'kv_xy': 0, 'ki_xy': 0, 'kp_z': 0, 'kv_z': 0, 'ki_z': 0}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.27 cm, best flown set 3.29 cm (33 s)
  A1      new: 1.1 cm | 1.3 cm                      best: 0.7 cm | 1.3 cm
  A8      new: 2.0 cm | 2.2 cm                      best: 2.1 cm | 2.2 cm
  CIRCLE  new: 5.2 cm | 5.1 cm                      best: 5.3 cm | 5.2 cm
  FIG8    new: 5.2 cm | 5.1 cm                      best: 5.3 cm | 5.2 cm
  A4      new: 2.5 cm | 3.0 cm                      best: 2.5 cm | 3.0 cm
```

Desk time of this command: 3038 s (ingest 2 s, fit 1484 s, tune 1514 s).
