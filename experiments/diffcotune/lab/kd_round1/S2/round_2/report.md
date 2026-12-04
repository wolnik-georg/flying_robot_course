# Round 2 report (S2, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **7.57 cm**; keep-best: round 2 (7.57 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 9.23 | yes |
| A8 | A8.csv | 1 | ok | False | False | 4.75 | yes |
| A4 | A4.csv | 1 | ok | False | False | 6.16 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 8.25 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 8.50 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.3181, -1.0405]
theta flown (factor to the default gains): {'Pxy': 0.81, 'Pz': 1.21, 'Dxy': 0.81, 'Dz': 1.21, 'Iz': 1.0835, 'KRxy': 1.21, 'KRz': 0.99, 'Kwxy': 0.9319, 'Kwz': 0.8476, 'KIxy': 0.81}
theta of the next round (factor to this round): {'Pxy': 1.1, 'Pz': 1.1, 'Dxy': 0.9, 'Dz': 1.0301, 'Iz': 1.1, 'KRxy': 1.1, 'KRz': 1.0406, 'Kwxy': 0.9, 'Kwz': 1.1, 'KIxy': 0.9408}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 30, 'Pz': 32, 'Dxy': 39, 'Dz': 0, 'Iz': 24, 'KRxy': 40, 'KRz': 0, 'Kwxy': 29, 'Kwz': 40, 'KIxy': 6}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 4.36 cm, best flown set 5.01 cm (47 s)
  A1      new: 2.9 cm | 3.1 cm                      best: 4.9 cm | 4.9 cm
  A8      new: 3.0 cm | 2.8 cm                      best: 3.2 cm | 3.0 cm
  CIRCLE  new: 6.3 cm | 5.5 cm                      best: 6.8 cm | 6.0 cm
  FIG8    new: 6.6 cm | 5.9 cm                      best: 6.9 cm | 6.3 cm
  A4      new: 3.8 cm | 3.7 cm                      best: 4.1 cm | 4.0 cm
```

Desk time of this command: 3027 s (ingest 3 s, fit 1467 s, tune 1509 s).
