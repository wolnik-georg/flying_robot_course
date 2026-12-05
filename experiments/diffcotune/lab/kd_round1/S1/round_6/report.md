# Round 6 report (S1, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **2.39 cm**; keep-best: round 2 (2.27 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 2.49 | yes |
| A8 | A8.csv | 1 | ok | False | False | 2.39 | yes |
| A4 | A4.csv | 1 | ok | False | False | 1.87 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 2.54 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 2.61 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 1.1125, -1.5056, 0.0]
theta flown (factor to the default gains): {'Pxy': 1.0823, 'Pz': 1.2206, 'Dxy': 0.6572, 'Dz': 1.4854, 'Iz': 1.7716, 'KRxy': 0.9898, 'KRz': 0.8825, 'Kwxy': 1.1019, 'Kwz': 0.8197, 'KIxy': 0.9184}
theta of the next round (factor to this round): {'Pxy': 1.0553, 'Pz': 1.1, 'Dxy': 0.9, 'Dz': 0.9942, 'Iz': 1.1, 'KRxy': 0.9623, 'KRz': 1.1, 'Kwxy': 0.9395, 'Kwz': 0.9486, 'KIxy': 1.0947}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 0, 'Pz': 38, 'Dxy': 30, 'Dz': 0, 'Iz': 39, 'KRxy': 0, 'KRz': 16, 'Kwxy': 0, 'Kwz': 0, 'KIxy': 1}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 4.43 cm, best flown set 6.33 cm (46 s)
  A1      new: 13.9 cm | 11.4 cm                    best: 24.0 cm floor | 17.5 cm
  A8      new: 2.1 cm | 1.9 cm                      best: 3.0 cm | 2.5 cm
  CIRCLE  new: 3.3 cm | 2.6 cm                      best: 3.4 cm | 2.5 cm
  FIG8    new: 3.3 cm | 2.7 cm                      best: 3.4 cm | 2.8 cm
  A4      new: 1.4 cm | 1.7 cm                      best: 2.0 cm | 2.3 cm
```

Desk time of this command: 2832 s (ingest 3 s, fit 1378 s, tune 1403 s).
