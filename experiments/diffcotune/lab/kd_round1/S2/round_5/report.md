# Round 5 report (S2, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **5.48 cm**; keep-best: round 5 (5.48 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 5.35 | yes |
| A8 | A8.csv | 1 | ok | False | False | 3.16 | yes |
| A4 | A4.csv | 1 | ok | False | False | 4.86 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 6.35 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 6.91 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.0014, -1.5741]
theta flown (factor to the default gains): {'Pxy': 1.0781, 'Pz': 1.6105, 'Dxy': 0.5905, 'Dz': 1.5082, 'Iz': 1.4421, 'KRxy': 1.6105, 'KRz': 1.2466, 'Kwxy': 0.9037, 'Kwz': 1.1281, 'KIxy': 0.9221}
theta of the next round (factor to this round): {'Pxy': 1.1, 'Pz': 0.9, 'Dxy': 0.9, 'Dz': 1.1, 'Iz': 1.1, 'KRxy': 1.093, 'KRz': 0.9185, 'Kwxy': 1.1, 'Kwz': 1.1, 'KIxy': 1.1}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 41, 'Pz': 40, 'Dxy': 40, 'Dz': 41, 'Iz': 41, 'KRxy': 38, 'KRz': 36, 'Kwxy': 41, 'Kwz': 41, 'KIxy': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 2.65 cm, best flown set 2.94 cm (36 s)
  A1      new: 0.7 cm | 0.8 cm                      best: 0.7 cm | 0.9 cm
  A8      new: 1.7 cm | 1.5 cm                      best: 1.9 cm | 1.7 cm
  CIRCLE  new: 4.7 cm | 3.9 cm                      best: 5.2 cm | 4.4 cm
  FIG8    new: 5.2 cm | 4.5 cm                      best: 5.7 cm | 5.0 cm
  A4      new: 1.8 cm | 1.6 cm                      best: 2.0 cm | 1.8 cm
```

Desk time of this command: 2730 s (ingest 3 s, fit 1360 s, tune 1329 s).
