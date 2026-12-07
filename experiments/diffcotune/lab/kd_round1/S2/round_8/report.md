# Round 8 report (S2, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **4.16 cm**; keep-best: round 6 (4.76 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 4.92 | yes |
| A8 | A8.csv | 1 | ok | False | False | 2.53 | yes |
| A4 | A4.csv | 1 | ok | False | False | 3.60 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 4.27 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 4.99 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.4791, -1.5892]
theta flown (factor to the default gains): {'Pxy': 1.435, 'Pz': 1.435, 'Dxy': 0.4305, 'Dz': 1.7937, 'Iz': 1.9194, 'KRxy': 1.8821, 'KRz': 0.9274, 'Kwxy': 1.2028, 'Kwz': 1.5015, 'KIxy': 1.2273}
theta of the next round (factor to this round): {'Pxy': 1.1, 'Pz': 0.9, 'Dxy': 0.9, 'Dz': 1.1, 'Iz': 1.1, 'KRxy': 1.1, 'KRz': 1.1, 'Kwxy': 1.0828, 'Kwz': 1.1, 'KIxy': 1.1}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 41, 'Pz': 40, 'Dxy': 40, 'Dz': 41, 'Iz': 41, 'KRxy': 41, 'KRz': 39, 'Kwxy': 5, 'Kwz': 41, 'KIxy': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 1.92 cm, best flown set 2.78 cm (51 s)
  A1      new: 0.9 cm | 0.9 cm                      best: 1.5 cm | 1.6 cm
  A8      new: 1.2 cm | 1.1 cm                      best: 1.7 cm | 1.5 cm
  CIRCLE  new: 3.3 cm | 2.7 cm                      best: 4.7 cm | 3.9 cm
  FIG8    new: 3.8 cm | 3.1 cm                      best: 5.2 cm | 4.5 cm
  A4      new: 1.2 cm | 1.1 cm                      best: 1.6 cm | 1.5 cm
```

Desk time of this command: 3210 s (ingest 3 s, fit 1525 s, tune 1630 s).
