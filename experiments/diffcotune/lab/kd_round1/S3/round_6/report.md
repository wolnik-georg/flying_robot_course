# Round 6 report (S3, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **2.12 cm**; keep-best: round 5 (2.20 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 2.43 | yes |
| A8 | A8.csv | 1 | ok | False | False | 1.86 | yes |
| A4 | A4.csv | 1 | ok | False | False | 1.76 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 2.42 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 2.03 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -1.0222, -2.9269, 0.0]
theta flown (factor to the default gains): {'Pxy': 1.448, 'Pz': 1.0054, 'Dxy': 0.9246, 'Dz': 1.7716, 'Iz': 1.7716, 'KRxy': 1.0874, 'KRz': 1.3755, 'Kwxy': 1.1931, 'Kwz': 0.9299, 'KIxy': 0.9707}
theta of the next round (factor to this round): {'Pxy': 1.0978, 'Pz': 1.0114, 'Dxy': 0.9552, 'Dz': 1.1, 'Iz': 1.1, 'KRxy': 1.0717, 'KRz': 1.0611, 'Kwxy': 1.0299, 'Kwz': 1.0704, 'KIxy': 0.9}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 9, 'Pz': 0, 'Dxy': 0, 'Dz': 40, 'Iz': 41, 'KRxy': 0, 'KRz': 0, 'Kwxy': 0, 'Kwz': 0, 'KIxy': 38}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 2.46 cm, best flown set 2.79 cm (48 s)
  A1      new: 3.1 cm | 3.0 cm                      best: 3.8 cm | 3.7 cm
  A8      new: 1.9 cm | 2.0 cm                      best: 2.1 cm | 2.2 cm
  CIRCLE  new: 2.6 cm | 2.2 cm                      best: 2.9 cm | 2.7 cm
  FIG8    new: 3.1 cm | 2.2 cm                      best: 3.4 cm | 2.5 cm
  A4      new: 2.2 cm | 2.4 cm                      best: 2.3 cm | 2.4 cm
```

Desk time of this command: 3220 s (ingest 3 s, fit 1546 s, tune 1622 s).
