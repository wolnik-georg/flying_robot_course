# Round 7 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **5.84 cm**; keep-best: round 7 (5.84 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 2.49 | yes |
| A8 | A8.csv | 1 | ok | False | False | 4.00 | yes |
| A4 | A4.csv | 1 | ok | False | False | 4.80 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 8.34 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 7.44 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.5427, -0.4412]
theta flown (factor to the default gains): {'kp_xy': 1.7522, 'kv_xy': 0.8947, 'ki_xy': 1.9487, 'kp_z': 1.9487, 'kv_z': 1.8791, 'ki_z': 1.9487}
theta of the next round (factor to this round): {'kp_xy': 1.1, 'kv_xy': 1.0355, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.1}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 40, 'kv_xy': 0, 'ki_xy': 41, 'kp_z': 41, 'kv_z': 40, 'ki_z': 38}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.72 cm, best flown set 3.93 cm (32 s)
  A1      new: 0.7 cm | 1.3 cm                      best: 1.0 cm | 1.3 cm
  A8      new: 3.3 cm | 3.4 cm                      best: 3.5 cm | 3.6 cm
  CIRCLE  new: 5.4 cm | 5.2 cm                      best: 5.6 cm | 5.4 cm
  FIG8    new: 5.2 cm | 5.1 cm                      best: 5.4 cm | 5.3 cm
  A4      new: 3.5 cm | 4.1 cm                      best: 3.9 cm | 4.5 cm
```

Desk time of this command: 4954 s (ingest 2 s, fit 3588 s, tune 1328 s).
