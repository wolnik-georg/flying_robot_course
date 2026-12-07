# Round 8 report (S3, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **1.92 cm**; keep-best: round 8 (1.92 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 2 | ok | False | False | 1.89 | yes |
| A8 | A8.csv | 1 | ok | False | False | 1.78 | yes |
| A4 | A4.csv | 1 | ok | False | False | 1.45 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 2.27 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 2.11 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -1.5709, -2.8927, 0.0]
theta flown (factor to the default gains): {'Pxy': 1.4954, 'Pz': 1.1185, 'Dxy': 0.7948, 'Dz': 2.1436, 'Iz': 2.1436, 'KRxy': 1.1291, 'KRz': 1.4284, 'Kwxy': 1.289, 'Kwz': 1.045, 'KIxy': 0.7863}
theta of the next round (factor to this round): {'Pxy': 1.1, 'Pz': 1.0168, 'Dxy': 1.0753, 'Dz': 1.1, 'Iz': 1.1, 'KRxy': 1.0163, 'KRz': 1.0539, 'Kwxy': 0.9337, 'Kwz': 1.1, 'KIxy': 0.9}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 39, 'Pz': 0, 'Dxy': 0, 'Dz': 41, 'Iz': 41, 'KRxy': 0, 'KRz': 0, 'Kwxy': 0, 'Kwz': 39, 'KIxy': 27}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 2.11 cm, best flown set 2.28 cm (49 s)
  A1      new: 2.4 cm | 2.3 cm                      best: 2.7 cm | 2.7 cm
  A8      new: 1.7 cm | 1.7 cm                      best: 1.7 cm | 1.9 cm
  CIRCLE  new: 2.3 cm | 2.0 cm                      best: 2.5 cm | 2.1 cm
  FIG8    new: 2.8 cm | 2.0 cm                      best: 2.9 cm | 2.2 cm
  A4      new: 2.0 cm | 2.1 cm                      best: 2.1 cm | 2.0 cm
```

Desk time of this command: 3414 s (ingest 3 s, fit 1624 s, tune 1734 s).
