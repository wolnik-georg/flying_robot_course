# Round 7 report (S2, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **4.75 cm**; keep-best: round 6 (4.76 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 5.40 | yes |
| A8 | A8.csv | 1 | ok | False | False | 2.85 | yes |
| A4 | A4.csv | 1 | ok | False | False | 4.22 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 5.09 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 5.65 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, -0.1069, -1.9086]
theta flown (factor to the default gains): {'Pxy': 1.3045, 'Pz': 1.5944, 'Dxy': 0.4783, 'Dz': 1.8249, 'Iz': 1.7449, 'KRxy': 1.711, 'KRz': 1.0305, 'Kwxy': 1.0935, 'Kwz': 1.365, 'KIxy': 1.1157}
theta of the next round (factor to this round): {'Pxy': 1.1, 'Pz': 0.9, 'Dxy': 0.9, 'Dz': 0.9829, 'Iz': 1.1, 'KRxy': 1.1, 'KRz': 0.9, 'Kwxy': 1.1, 'Kwz': 1.1, 'KIxy': 1.1}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 41, 'Pz': 40, 'Dxy': 40, 'Dz': 0, 'Iz': 41, 'KRxy': 38, 'KRz': 34, 'Kwxy': 41, 'Kwz': 41, 'KIxy': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 2.08 cm, best flown set 2.62 cm (50 s)
  A1      new: 0.6 cm | 0.7 cm                      best: 0.7 cm | 0.8 cm
  A8      new: 1.3 cm | 1.2 cm                      best: 1.7 cm | 1.5 cm
  CIRCLE  new: 3.7 cm | 3.0 cm                      best: 4.7 cm | 3.9 cm
  FIG8    new: 4.2 cm | 3.6 cm                      best: 5.2 cm | 4.5 cm
  A4      new: 1.3 cm | 1.2 cm                      best: 1.7 cm | 1.5 cm
```

Desk time of this command: 3185 s (ingest 4 s, fit 1512 s, tune 1617 s).
