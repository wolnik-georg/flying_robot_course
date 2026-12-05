# Round 7 report (S1, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **2.36 cm**; keep-best: round 2 (2.27 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 1.95 | yes |
| A8 | A8.csv | 1 | ok | False | False | 2.52 | yes |
| A4 | A4.csv | 1 | ok | False | False | 1.61 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 2.93 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 2.54 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.9998, -1.9415, 0.0]
theta flown (factor to the default gains): {'Pxy': 1.1421, 'Pz': 1.3427, 'Dxy': 0.5915, 'Dz': 1.4768, 'Iz': 1.9487, 'KRxy': 0.9525, 'KRz': 0.9708, 'Kwxy': 1.0353, 'Kwz': 0.7775, 'KIxy': 1.0053}
theta of the next round (factor to this round): {'Pxy': 1.0131, 'Pz': 1.1, 'Dxy': 0.9, 'Dz': 1.1, 'Iz': 1.1, 'KRxy': 0.9867, 'KRz': 0.9009, 'Kwxy': 1.0277, 'Kwz': 1.0187, 'KIxy': 0.9354}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 0, 'Pz': 39, 'Dxy': 28, 'Dz': 30, 'Iz': 34, 'KRxy': 0, 'KRz': 19, 'Kwxy': 0, 'Kwz': 0, 'KIxy': 0}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 3.24 cm, best flown set 4.19 cm (41 s)
  A1      new: 7.5 cm | 6.5 cm                      best: 11.9 cm | 8.8 cm
  A8      new: 2.0 cm | 1.9 cm                      best: 2.8 cm | 2.3 cm
  CIRCLE  new: 3.2 cm | 2.5 cm                      best: 3.4 cm | 2.5 cm
  FIG8    new: 3.2 cm | 2.7 cm                      best: 3.4 cm | 2.8 cm
  A4      new: 1.3 cm | 1.7 cm                      best: 1.8 cm | 2.2 cm
```

Desk time of this command: 2764 s (ingest 3 s, fit 1349 s, tune 1369 s).
