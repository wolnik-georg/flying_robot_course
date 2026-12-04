# Round 4 report (S1, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **2.56 cm**; keep-best: round 2 (2.27 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 2.99 | yes |
| A8 | A8.csv | 1 | ok | False | False | 2.23 | yes |
| A4 | A4.csv | 1 | ok | False | False | 1.83 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 2.74 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 2.85 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.9352, -1.3892, 0.0]
theta flown (factor to the default gains): {'Pxy': 1.0537, 'Pz': 1.0088, 'Dxy': 0.714, 'Dz': 1.2276, 'Iz': 1.4641, 'KRxy': 1.0229, 'KRz': 0.7492, 'Kwxy': 1.2225, 'Kwz': 0.8403, 'KIxy': 0.759}
theta of the next round (factor to this round): {'Pxy': 0.9337, 'Pz': 1.1, 'Dxy': 1.0228, 'Dz': 1.1, 'Iz': 1.1, 'KRxy': 1.0226, 'KRz': 1.071, 'Kwxy': 0.9775, 'Kwz': 1.0195, 'KIxy': 1.1}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 0, 'Pz': 41, 'Dxy': 0, 'Dz': 41, 'Iz': 41, 'KRxy': 0, 'KRz': 24, 'Kwxy': 0, 'Kwz': 0, 'KIxy': 40}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 2.80 cm, best flown set 2.92 cm (46 s)
  A1      new: 3.3 cm | 3.3 cm                      best: 4.0 cm | 4.6 cm
  A8      new: 2.1 cm | 2.1 cm                      best: 2.4 cm | 2.1 cm
  CIRCLE  new: 3.7 cm | 2.8 cm                      best: 3.4 cm | 2.5 cm
  FIG8    new: 3.6 cm | 3.1 cm                      best: 3.4 cm | 2.8 cm
  A4      new: 1.7 cm | 2.2 cm                      best: 1.9 cm | 2.2 cm
```

Desk time of this command: 5779 s (ingest 3 s, fit 1390 s, tune 4338 s).
