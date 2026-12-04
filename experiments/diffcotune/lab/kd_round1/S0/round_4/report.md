# Round 4 report (S0, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **7.55 cm**; keep-best: round 4 (7.55 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 10.14 | yes |
| A8 | A8.csv | 1 | ok | False | False | 5.00 | yes |
| A4 | A4.csv | 1 | ok | False | False | 7.06 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 6.92 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 7.73 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.0276, -0.5324]
theta flown (factor to the default gains): {'Pxy': 0.9801, 'Pz': 1.3028, 'Dxy': 0.7505, 'Dz': 1.4641, 'Iz': 1.0796, 'KRxy': 1.4641, 'KRz': 1.332, 'Kwxy': 0.9187, 'Kwz': 1.1979, 'KIxy': 0.912}
theta of the next round (factor to this round): {'Pxy': 1.1, 'Pz': 1.1, 'Dxy': 0.9791, 'Dz': 1.1, 'Iz': 1.1, 'KRxy': 1.1, 'KRz': 1.1, 'Kwxy': 1.0066, 'Kwz': 1.1, 'KIxy': 1.1}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 37, 'Pz': 40, 'Dxy': 0, 'Dz': 40, 'Iz': 41, 'KRxy': 28, 'KRz': 41, 'Kwxy': 0, 'Kwz': 41, 'KIxy': 33}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 5.26 cm, best flown set 5.80 cm (35 s)
  A1      new: 7.2 cm | 7.0 cm                      best: 8.0 cm | 7.9 cm
  A8      new: 3.6 cm | 3.4 cm                      best: 3.9 cm | 3.7 cm
  CIRCLE  new: 5.6 cm | 4.8 cm                      best: 6.0 cm | 5.2 cm
  FIG8    new: 5.8 cm | 5.1 cm                      best: 6.2 cm | 5.5 cm
  A4      new: 5.1 cm | 5.1 cm                      best: 5.8 cm | 5.8 cm
```

Desk time of this command: 5418 s (ingest 3 s, fit 4144 s, tune 1235 s).
