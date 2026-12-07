# Round 8 report (S0, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **4.13 cm**; keep-best: round 7 (4.19 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 4.44 | yes |
| A8 | A8.csv | 1 | ok | False | False | 2.81 | yes |
| A4 | A4.csv | 1 | ok | False | False | 3.30 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 4.68 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 4.99 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.3627, -1.825]
theta flown (factor to the default gains): {'Pxy': 1.435, 'Pz': 1.9074, 'Dxy': 0.5357, 'Dz': 2.1436, 'Iz': 1.5807, 'KRxy': 2.1436, 'KRz': 1.0681, 'Kwxy': 1.231, 'Kwz': 1.7538, 'KIxy': 1.3352}
theta of the next round (factor to this round): {'Pxy': 1.1, 'Pz': 1.1, 'Dxy': 0.9, 'Dz': 1.0714, 'Iz': 1.1, 'KRxy': 1.1, 'KRz': 0.9, 'Kwxy': 1.1, 'Kwz': 1.1, 'KIxy': 1.1}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 41, 'Pz': 41, 'Dxy': 40, 'Dz': 0, 'Iz': 41, 'KRxy': 41, 'KRz': 39, 'Kwxy': 41, 'Kwz': 41, 'KIxy': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 2.65 cm, best flown set 3.32 cm (49 s)
  A1      new: 2.9 cm | 2.8 cm                      best: 3.6 cm | 3.6 cm
  A8      new: 1.7 cm | 1.5 cm                      best: 2.1 cm | 1.9 cm
  CIRCLE  new: 3.6 cm | 2.9 cm                      best: 4.4 cm | 3.7 cm
  FIG8    new: 3.9 cm | 3.3 cm                      best: 4.8 cm | 4.2 cm
  A4      new: 2.0 cm | 1.9 cm                      best: 2.5 cm | 2.4 cm
```

Desk time of this command: 7090 s (ingest 3 s, fit 1340 s, tune 5695 s).
