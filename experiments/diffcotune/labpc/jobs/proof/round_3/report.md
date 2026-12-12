# Round 3 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **7.25 cm**; keep-best: round 3 (7.25 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 3.06 | yes |
| A8 | A8.csv | 1 | ok | False | False | 5.41 | yes |
| A4 | A4.csv | 1 | ok | False | False | 5.86 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 9.74 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 9.73 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.1813, -0.6907]
theta flown (factor to the default gains): {'kp_xy': 1.331, 'kv_xy': 0.729, 'ki_xy': 1.331, 'kp_z': 1.331, 'kv_z': 1.331, 'ki_z': 1.331}
theta of the next round (factor to this round): {'kp_xy': 1.1, 'kv_xy': 0.9275, 'ki_xy': 1.1, 'kp_z': 1.1, 'kv_z': 1.1, 'ki_z': 1.1}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 41, 'kv_xy': 0, 'ki_xy': 41, 'kp_z': 41, 'kv_z': 41, 'ki_z': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 4.03 cm, best flown set 4.30 cm (33 s)
  A1      new: 1.0 cm | 1.5 cm                      best: 0.8 cm | 1.5 cm
  A8      new: 3.4 cm | 3.5 cm                      best: 3.6 cm | 3.7 cm
  CIRCLE  new: 5.9 cm | 5.7 cm                      best: 6.2 cm | 6.1 cm
  FIG8    new: 5.7 cm | 5.5 cm                      best: 6.0 cm | 5.9 cm
  A4      new: 3.8 cm | 4.4 cm                      best: 4.3 cm | 4.9 cm
```

Desk time of this command: 3353 s (ingest 3 s, fit 1911 s, tune 1402 s).
