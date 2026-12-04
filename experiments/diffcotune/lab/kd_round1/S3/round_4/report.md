# Round 4 report (S3, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **2.52 cm**; keep-best: round 4 (2.52 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 2.87 | yes |
| A8 | A8.csv | 1 | ok | False | False | 2.26 | yes |
| A4 | A4.csv | 1 | ok | False | False | 1.86 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 2.69 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 2.77 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.5678, -2.0324, 0.0]
theta flown (factor to the default gains): {'Pxy': 1.3636, 'Pz': 0.9801, 'Dxy': 0.7641, 'Dz': 1.4641, 'Iz': 1.4641, 'KRxy': 0.9668, 'KRz': 1.1368, 'Kwxy': 1.1568, 'Kwz': 0.8028, 'KIxy': 0.8335}
theta of the next round (factor to this round): {'Pxy': 1.0619, 'Pz': 0.9326, 'Dxy': 1.1, 'Dz': 1.1, 'Iz': 1.1, 'KRxy': 1.0483, 'KRz': 1.1, 'Kwxy': 0.9743, 'Kwz': 1.053, 'KIxy': 1.1}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 0, 'Pz': 0, 'Dxy': 34, 'Dz': 41, 'Iz': 41, 'KRxy': 0, 'KRz': 40, 'Kwxy': 0, 'Kwz': 0, 'KIxy': 33}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 2.82 cm, best flown set 3.02 cm (42 s)
  A1      new: 4.0 cm | 3.6 cm                      best: 4.7 cm | 4.4 cm
  A8      new: 2.1 cm | 2.2 cm                      best: 2.2 cm | 2.3 cm
  CIRCLE  new: 2.9 cm | 2.7 cm                      best: 3.1 cm | 2.9 cm
  FIG8    new: 3.4 cm | 2.4 cm                      best: 3.5 cm | 2.6 cm
  A4      new: 2.3 cm | 2.4 cm                      best: 2.2 cm | 2.2 cm
```

Desk time of this command: 5971 s (ingest 3 s, fit 4423 s, tune 1501 s).
