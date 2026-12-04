# Round 3 report (S0, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **8.75 cm**; keep-best: round 3 (8.75 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 12.60 | yes |
| A8 | A8.csv | 1 | ok | False | False | 5.58 | yes |
| A4 | A4.csv | 1 | ok | False | False | 8.59 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 7.62 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 7.84 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.1775, -0.5802]
theta flown (factor to the default gains): {'Pxy': 0.891, 'Pz': 1.1843, 'Dxy': 0.8339, 'Dz': 1.331, 'Iz': 0.9815, 'KRxy': 1.331, 'KRz': 1.2808, 'Kwxy': 0.891, 'Kwz': 1.089, 'KIxy': 0.891}
theta of the next round (factor to this round): {'Pxy': 1.1, 'Pz': 1.1, 'Dxy': 0.9, 'Dz': 1.1, 'Iz': 1.1, 'KRxy': 1.1, 'KRz': 1.04, 'Kwxy': 1.0311, 'Kwz': 1.1, 'KIxy': 1.0235}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 29, 'Pz': 41, 'Dxy': 27, 'Dz': 40, 'Iz': 34, 'KRxy': 34, 'KRz': 0, 'Kwxy': 0, 'Kwz': 20, 'KIxy': 0}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 5.17 cm, best flown set 5.74 cm (47 s)
  A1      new: 6.1 cm | 6.0 cm                      best: 7.1 cm | 7.0 cm
  A8      new: 3.5 cm | 3.3 cm                      best: 3.9 cm | 3.7 cm
  CIRCLE  new: 6.0 cm | 5.2 cm                      best: 6.5 cm | 5.7 cm
  FIG8    new: 6.1 cm | 5.5 cm                      best: 6.5 cm | 5.9 cm
  A4      new: 5.0 cm | 5.0 cm                      best: 5.6 cm | 5.6 cm
```

Desk time of this command: 2800 s (ingest 3 s, fit 1371 s, tune 1377 s).
