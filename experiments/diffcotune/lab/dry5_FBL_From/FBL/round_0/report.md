# Round 0 report (FBL, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **7.01 cm**; keep-best: round 0 (7.01 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1_dry_merged_usd.csv | 1 | ok | False | False | 1.28 | yes |
| A8 | A8_dry_merged_usd.csv | 1 | ok | False | False | 2.32 | yes |
| CIRCLE | CIRCLE_dry_merged_usd.csv | 1 | ok | False | False | 1.47 | yes |
| FIG8 | FIG8_dry_merged_usd.csv | 1 | ok | False | False | 1.35 | yes |
| A4 | A4_dry_merged_usd.csv | 1 | ok | False | False | 15.33 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0648, 0.061, 0.0715, -0.065]
theta flown (factor to the default gains): {'kp_xy': 1.0, 'kv_xy': 1.0, 'ki_xy': 1.0, 'kp_z': 1.0, 'kv_z': 1.0, 'ki_z': 1.0}
theta of the next round (factor to this round): {'kp_xy': 1.25, 'kv_xy': 1.0904, 'ki_xy': 1.25, 'kp_z': 1.25, 'kv_z': 1.25, 'ki_z': 0.8336}
gain-limit hits per gain (of 51 evaluations): {'kp_xy': 27, 'kv_xy': 0, 'ki_xy': 27, 'kp_z': 15, 'kv_z': 27, 'ki_z': 0}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.24 cm, best flown set 4.25 cm (22 s)
  A1      new: 0.3 cm | 0.3 cm                      best: 0.6 cm | 0.6 cm
  A8      new: 2.1 cm | 2.0 cm                      best: 2.6 cm | 2.4 cm
  CIRCLE  new: 0.6 cm | 0.7 cm                      best: 0.8 cm | 0.9 cm
  FIG8    new: 0.5 cm | 0.6 cm                      best: 0.7 cm | 0.7 cm
  A4      new: 12.5 cm | 12.6 cm                    best: 16.6 cm | 16.6 cm
```

Desk time of this command: 1741 s (ingest 1 s, fit 825 s, tune 888 s).
