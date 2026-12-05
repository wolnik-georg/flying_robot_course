# Round 5 report (S3, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **2.20 cm**; keep-best: round 5 (2.20 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 2.12 | yes |
| A8 | A8.csv | 1 | ok | False | False | 1.81 | yes |
| A4 | A4.csv | 1 | ok | False | False | 1.58 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 2.43 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 2.82 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.7833, -2.4799, 0.0]
theta flown (factor to the default gains): {'Pxy': 1.448, 'Pz': 0.914, 'Dxy': 0.8405, 'Dz': 1.6105, 'Iz': 1.6105, 'KRxy': 1.0135, 'KRz': 1.2504, 'Kwxy': 1.1271, 'Kwz': 0.8453, 'KIxy': 0.9169}
theta of the next round (factor to this round): {'Pxy': 1.0, 'Pz': 1.1, 'Dxy': 1.1, 'Dz': 1.1, 'Iz': 1.1, 'KRxy': 1.073, 'KRz': 1.1, 'Kwxy': 1.0586, 'Kwz': 1.1, 'KIxy': 1.0587}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 0, 'Pz': 40, 'Dxy': 37, 'Dz': 36, 'Iz': 41, 'KRxy': 0, 'KRz': 6, 'Kwxy': 0, 'Kwz': 34, 'KIxy': 0}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 2.71 cm, best flown set 2.80 cm (52 s)
  A1      new: 3.7 cm | 3.4 cm                      best: 3.9 cm | 3.6 cm
  A8      new: 2.1 cm | 2.2 cm                      best: 2.2 cm | 2.2 cm
  CIRCLE  new: 2.9 cm | 2.5 cm                      best: 2.9 cm | 2.7 cm
  FIG8    new: 3.4 cm | 2.4 cm                      best: 3.4 cm | 2.4 cm
  A4      new: 2.2 cm | 2.5 cm                      best: 2.3 cm | 2.4 cm
```

Desk time of this command: 3167 s (ingest 3 s, fit 1494 s, tune 1616 s).
