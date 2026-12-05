# Round 5 report (S0, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **6.31 cm**; keep-best: round 5 (6.31 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 7.47 | yes |
| A8 | A8.csv | 1 | ok | False | False | 4.19 | yes |
| A4 | A4.csv | 1 | ok | False | False | 6.62 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 6.12 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 6.68 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.2797, -0.9336]
theta flown (factor to the default gains): {'Pxy': 1.0781, 'Pz': 1.433, 'Dxy': 0.7348, 'Dz': 1.6105, 'Iz': 1.1876, 'KRxy': 1.6105, 'KRz': 1.4652, 'Kwxy': 0.9248, 'Kwz': 1.3177, 'KIxy': 1.0032}
theta of the next round (factor to this round): {'Pxy': 1.1, 'Pz': 1.1, 'Dxy': 0.9, 'Dz': 1.1, 'Iz': 1.1, 'KRxy': 1.1, 'KRz': 0.9, 'Kwxy': 1.1, 'Kwz': 1.1, 'KIxy': 1.1}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 41, 'Pz': 41, 'Dxy': 40, 'Dz': 41, 'Iz': 41, 'KRxy': 41, 'KRz': 39, 'Kwxy': 41, 'Kwz': 41, 'KIxy': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 5.35 cm, best flown set 6.08 cm (48 s)
  A1      new: 8.9 cm | 8.7 cm                      best: 10.5 cm | 10.2 cm
  A8      new: 3.4 cm | 3.3 cm                      best: 3.9 cm | 3.7 cm
  CIRCLE  new: 5.1 cm | 4.4 cm                      best: 5.6 cm | 4.9 cm
  FIG8    new: 5.3 cm | 4.7 cm                      best: 5.8 cm | 5.2 cm
  A4      new: 4.9 cm | 4.8 cm                      best: 5.6 cm | 5.4 cm
```

Desk time of this command: 2683 s (ingest 3 s, fit 1251 s, tune 1379 s).
