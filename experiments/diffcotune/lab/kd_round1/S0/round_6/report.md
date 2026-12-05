# Round 6 report (S0, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **5.21 cm**; keep-best: round 6 (5.21 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 5.66 | yes |
| A8 | A8.csv | 1 | ok | False | False | 3.67 | yes |
| A4 | A4.csv | 1 | ok | False | False | 5.31 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 5.37 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 5.75 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 0.282, -1.3095]
theta flown (factor to the default gains): {'Pxy': 1.1859, 'Pz': 1.5764, 'Dxy': 0.6613, 'Dz': 1.7716, 'Iz': 1.3063, 'KRxy': 1.7716, 'KRz': 1.3187, 'Kwxy': 1.0173, 'Kwz': 1.4495, 'KIxy': 1.1035}
theta of the next round (factor to this round): {'Pxy': 1.1, 'Pz': 1.1, 'Dxy': 0.9, 'Dz': 1.1, 'Iz': 1.1, 'KRxy': 1.1, 'KRz': 0.9, 'Kwxy': 1.1, 'Kwz': 1.1, 'KIxy': 1.1}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 41, 'Pz': 41, 'Dxy': 40, 'Dz': 41, 'Iz': 41, 'KRxy': 41, 'KRz': 40, 'Kwxy': 41, 'Kwz': 41, 'KIxy': 41}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 4.75 cm, best flown set 5.29 cm (48 s)
  A1      new: 7.9 cm | 7.7 cm                      best: 8.8 cm | 8.7 cm
  A8      new: 3.0 cm | 2.9 cm                      best: 3.4 cm | 3.3 cm
  CIRCLE  new: 4.6 cm | 3.9 cm                      best: 5.1 cm | 4.4 cm
  FIG8    new: 4.9 cm | 4.2 cm                      best: 5.3 cm | 4.7 cm
  A4      new: 4.2 cm | 4.1 cm                      best: 4.7 cm | 4.6 cm
```

Desk time of this command: 2693 s (ingest 3 s, fit 1286 s, tune 1354 s).
