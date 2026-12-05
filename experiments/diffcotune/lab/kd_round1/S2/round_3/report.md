# Round 3 report (S2, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **6.98 cm**; keep-best: round 3 (6.98 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 7.65 | yes |
| A8 | A8.csv | 1 | ok | False | False | 4.01 | yes |
| A4 | A4.csv | 1 | ok | False | False | 6.07 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 8.17 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 8.07 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.575, -0.9631]
theta flown (factor to the default gains): {'Pxy': 0.891, 'Pz': 1.331, 'Dxy': 0.729, 'Dz': 1.2465, 'Iz': 1.1918, 'KRxy': 1.331, 'KRz': 1.0302, 'Kwxy': 0.8387, 'Kwz': 0.9323, 'KIxy': 0.7621}
theta of the next round (factor to this round): {'Pxy': 1.1, 'Pz': 1.1, 'Dxy': 0.9, 'Dz': 1.1, 'Iz': 1.1, 'KRxy': 1.1, 'KRz': 1.1, 'Kwxy': 0.9795, 'Kwz': 1.1, 'KIxy': 1.1}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 41, 'Pz': 41, 'Dxy': 20, 'Dz': 39, 'Iz': 41, 'KRxy': 37, 'KRz': 30, 'Kwxy': 0, 'Kwz': 40, 'KIxy': 38}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 4.96 cm, best flown set 5.47 cm (48 s)
  A1      new: 5.4 cm | 5.5 cm                      best: 6.0 cm | 6.2 cm
  A8      new: 3.4 cm | 3.3 cm                      best: 3.8 cm | 3.7 cm
  CIRCLE  new: 5.9 cm | 5.1 cm                      best: 6.4 cm | 5.6 cm
  FIG8    new: 6.2 cm | 5.6 cm                      best: 6.6 cm | 6.0 cm
  A4      new: 4.6 cm | 4.5 cm                      best: 5.3 cm | 5.2 cm
```

Desk time of this command: 2901 s (ingest 3 s, fit 1341 s, tune 1508 s).
