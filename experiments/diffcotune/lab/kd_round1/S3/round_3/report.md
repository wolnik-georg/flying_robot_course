# Round 3 report (S3, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **2.76 cm**; keep-best: round 3 (2.76 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 3.13 | yes |
| A8 | A8.csv | 1 | ok | False | False | 2.33 | yes |
| A4 | A4.csv | 1 | ok | False | False | 2.05 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 2.95 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 3.17 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.3715, -1.5943, 0.0]
theta flown (factor to the default gains): {'Pxy': 1.307, 'Pz': 0.891, 'Dxy': 0.7899, 'Dz': 1.331, 'Iz': 1.331, 'KRxy': 0.9908, 'KRz': 1.0334, 'Kwxy': 1.2109, 'Kwz': 0.7972, 'KIxy': 0.9262}
theta of the next round (factor to this round): {'Pxy': 1.0434, 'Pz': 1.1, 'Dxy': 0.9673, 'Dz': 1.1, 'Iz': 1.1, 'KRxy': 0.9758, 'KRz': 1.1, 'Kwxy': 0.9554, 'Kwz': 1.0069, 'KIxy': 0.9}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 0, 'Pz': 30, 'Dxy': 0, 'Dz': 41, 'Iz': 41, 'KRxy': 0, 'KRz': 31, 'Kwxy': 0, 'Kwz': 0, 'KIxy': 35}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.01 cm, best flown set 3.22 cm (52 s)
  A1      new: 4.9 cm | 4.2 cm                      best: 5.3 cm | 4.7 cm
  A8      new: 2.2 cm | 2.2 cm                      best: 2.3 cm | 2.4 cm
  CIRCLE  new: 3.1 cm | 2.9 cm                      best: 3.3 cm | 3.0 cm
  FIG8    new: 3.5 cm | 2.6 cm                      best: 3.7 cm | 2.8 cm
  A4      new: 2.2 cm | 2.3 cm                      best: 2.4 cm | 2.4 cm
```

Desk time of this command: 3463 s (ingest 3 s, fit 1753 s, tune 1653 s).
