# Round 7 report (S0, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **4.19 cm**; keep-best: round 7 (4.19 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 4.04 | yes |
| A8 | A8.csv | 1 | ok | False | False | 3.36 | yes |
| A4 | A4.csv | 1 | ok | False | False | 3.22 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 4.79 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 5.21 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.1564, -1.6463]
theta flown (factor to the default gains): {'Pxy': 1.3045, 'Pz': 1.734, 'Dxy': 0.5952, 'Dz': 1.9487, 'Iz': 1.437, 'KRxy': 1.9487, 'KRz': 1.1868, 'Kwxy': 1.1191, 'Kwz': 1.5944, 'KIxy': 1.2138}
theta of the next round (factor to this round): {'Pxy': 1.1, 'Pz': 1.1, 'Dxy': 0.9, 'Dz': 1.1, 'Iz': 1.1, 'KRxy': 1.1, 'KRz': 0.9, 'Kwxy': 1.1, 'Kwz': 1.1, 'KIxy': 1.1}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 41, 'Pz': 41, 'Dxy': 40, 'Dz': 41, 'Iz': 41, 'KRxy': 41, 'KRz': 28, 'Kwxy': 41, 'Kwz': 41, 'KIxy': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.27 cm, best flown set 3.65 cm (45 s)
  A1      new: 4.2 cm | 4.1 cm                      best: 4.6 cm | 4.6 cm
  A8      new: 2.1 cm | 1.9 cm                      best: 2.3 cm | 2.1 cm
  CIRCLE  new: 4.0 cm | 3.3 cm                      best: 4.5 cm | 3.8 cm
  FIG8    new: 4.4 cm | 3.7 cm                      best: 4.8 cm | 4.2 cm
  A4      new: 2.6 cm | 2.5 cm                      best: 2.9 cm | 2.8 cm
```

Desk time of this command: 7278 s (ingest 4 s, fit 1683 s, tune 5544 s).
