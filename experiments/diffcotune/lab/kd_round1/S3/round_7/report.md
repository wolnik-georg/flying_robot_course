# Round 7 report (S3, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **2.13 cm**; keep-best: round 5 (2.20 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 2 | ok | False | False | 2.34 | yes |
| A8 | A8.csv | 1 | ok | False | False | 1.94 | yes |
| A4 | A4.csv | 1 | ok | False | False | 1.55 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 1.94 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 2.68 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -1.2955, -2.6077, 0.0]
theta flown (factor to the default gains): {'Pxy': 1.5896, 'Pz': 1.0168, 'Dxy': 0.8831, 'Dz': 1.9487, 'Iz': 1.9487, 'KRxy': 1.1654, 'KRz': 1.4596, 'Kwxy': 1.2289, 'Kwz': 0.9953, 'KIxy': 0.8736}
theta of the next round (factor to this round): {'Pxy': 0.9407, 'Pz': 1.1, 'Dxy': 0.9, 'Dz': 1.1, 'Iz': 1.1, 'KRxy': 0.9688, 'KRz': 0.9786, 'Kwxy': 1.049, 'Kwz': 1.0499, 'KIxy': 0.9}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 7, 'Pz': 17, 'Dxy': 24, 'Dz': 31, 'Iz': 41, 'KRxy': 0, 'KRz': 0, 'Kwxy': 0, 'Kwz': 0, 'KIxy': 36}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 2.31 cm, best flown set 2.79 cm (60 s)
  A1      new: 2.8 cm | 2.7 cm                      best: 3.7 cm | 3.8 cm
  A8      new: 1.6 cm | 1.9 cm                      best: 2.1 cm | 2.2 cm
  CIRCLE  new: 2.5 cm | 2.1 cm                      best: 2.9 cm | 2.7 cm
  FIG8    new: 2.9 cm | 2.2 cm                      best: 3.4 cm | 2.5 cm
  A4      new: 2.1 cm | 2.2 cm                      best: 2.3 cm | 2.3 cm
```

Desk time of this command: 3712 s (ingest 3 s, fit 1645 s, tune 2002 s).
