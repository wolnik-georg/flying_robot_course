# Round 0 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **7.85 cm**; keep-best: round 0 (7.85 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1_dry_merged_usd.csv | 1 | ok | False | False | 0.30 | yes |
| A8 | A8_dry_merged_usd.csv | 1 | ok | False | False | 3.17 | yes |
| CIRCLE | CIRCLE_dry_merged_usd.csv | 1 | ok | False | False | 1.47 | yes |
| FIG8 | FIG8_dry_merged_usd.csv | 1 | ok | False | False | 1.35 | yes |
| A4 | A4_dry_merged_usd.csv | 1 | ok | False | False | 17.15 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0996, -0.0121, -0.0803, -0.099]
theta flown (factor to the default gains): {'kp_xy': 1.0, 'kv_xy': 1.0, 'ki_xy': 1.0, 'kp_z': 1.0, 'kv_z': 1.0, 'ki_z': 1.0}
theta of the next round (factor to this round): {'kp_xy': 1.25, 'kv_xy': 0.8521, 'ki_xy': 1.25, 'kp_z': 1.25, 'kv_z': 1.25, 'ki_z': 1.25}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 27, 'kv_xy': 0, 'ki_xy': 27, 'kp_z': 28, 'kv_z': 26, 'ki_z': 23}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.09 cm, best flown set 3.87 cm (21 s)
  A1      new: 0.6 cm | 0.6 cm                      best: 0.5 cm | 0.5 cm
  A8      new: 2.3 cm | 2.0 cm                      best: 2.6 cm | 2.3 cm
  CIRCLE  new: 0.6 cm | 0.6 cm                      best: 0.7 cm | 0.8 cm
  FIG8    new: 0.5 cm | 0.6 cm                      best: 0.6 cm | 0.7 cm
  A4      new: 11.6 cm | 11.6 cm                    best: 15.1 cm | 14.9 cm
```

Desk time of this command: 1536 s (ingest 1 s, fit 735 s, tune 773 s).
