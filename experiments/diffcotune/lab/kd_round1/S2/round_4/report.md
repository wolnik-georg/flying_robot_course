# Round 4 report (S2, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **6.38 cm**; keep-best: round 4 (6.38 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 6.72 | yes |
| A8 | A8.csv | 1 | ok | False | False | 3.98 | yes |
| A4 | A4.csv | 1 | ok | False | False | 5.75 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 7.05 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 7.73 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.4628, -1.1648]
theta flown (factor to the default gains): {'Pxy': 0.9801, 'Pz': 1.4641, 'Dxy': 0.6561, 'Dz': 1.3711, 'Iz': 1.311, 'KRxy': 1.4641, 'KRz': 1.1332, 'Kwxy': 0.8215, 'Kwz': 1.0256, 'KIxy': 0.8383}
theta of the next round (factor to this round): {'Pxy': 1.1, 'Pz': 1.1, 'Dxy': 0.9, 'Dz': 1.1, 'Iz': 1.1, 'KRxy': 1.1, 'KRz': 1.1, 'Kwxy': 1.1, 'Kwz': 1.1, 'KIxy': 1.1}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 41, 'Pz': 41, 'Dxy': 40, 'Dz': 41, 'Iz': 41, 'KRxy': 41, 'KRz': 38, 'Kwxy': 41, 'Kwz': 41, 'KIxy': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.98 cm, best flown set 4.42 cm (46 s)
  A1      new: 3.7 cm | 3.8 cm                      best: 4.1 cm | 4.3 cm
  A8      new: 2.7 cm | 2.6 cm                      best: 3.0 cm | 2.9 cm
  CIRCLE  new: 5.3 cm | 4.5 cm                      best: 5.8 cm | 5.0 cm
  FIG8    new: 5.7 cm | 5.1 cm                      best: 6.2 cm | 5.5 cm
  A4      new: 3.3 cm | 3.1 cm                      best: 3.7 cm | 3.5 cm
```

Desk time of this command: 3036 s (ingest 3 s, fit 1435 s, tune 1550 s).
