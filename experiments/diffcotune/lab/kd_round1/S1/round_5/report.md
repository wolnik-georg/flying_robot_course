# Round 5 report (S1, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **2.59 cm**; keep-best: round 2 (2.27 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 1.54 | yes |
| A8 | A8.csv | 1 | ok | False | False | 2.74 | yes |
| A4 | A4.csv | 1 | ok | False | False | 2.19 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 3.12 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 3.00 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.9661, -1.2122, 0.0]
theta flown (factor to the default gains): {'Pxy': 0.9839, 'Pz': 1.1097, 'Dxy': 0.7302, 'Dz': 1.3504, 'Iz': 1.6105, 'KRxy': 1.0461, 'KRz': 0.8023, 'Kwxy': 1.1949, 'Kwz': 0.8567, 'KIxy': 0.8349}
theta of the next round (factor to this round): {'Pxy': 1.1, 'Pz': 1.1, 'Dxy': 0.9, 'Dz': 1.1, 'Iz': 1.1, 'KRxy': 0.9462, 'KRz': 1.1, 'Kwxy': 0.9221, 'Kwz': 0.9568, 'KIxy': 1.1}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 40, 'Pz': 41, 'Dxy': 36, 'Dz': 40, 'Iz': 41, 'KRxy': 0, 'KRz': 23, 'Kwxy': 0, 'Kwz': 0, 'KIxy': 33}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 2.55 cm, best flown set 3.01 cm (47 s)
  A1      new: 3.0 cm | 2.6 cm                      best: 4.2 cm | 4.7 cm
  A8      new: 2.2 cm | 2.1 cm                      best: 2.8 cm | 2.3 cm
  CIRCLE  new: 3.4 cm | 2.6 cm                      best: 3.4 cm | 2.5 cm
  FIG8    new: 3.4 cm | 2.9 cm                      best: 3.4 cm | 2.8 cm
  A4      new: 1.4 cm | 1.9 cm                      best: 1.8 cm | 2.2 cm
```

Desk time of this command: 2633 s (ingest 2 s, fit 1206 s, tune 1376 s).
