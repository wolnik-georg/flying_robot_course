# Round 3 report (S1, method version "A + B")

Real cost (mean of the 5 usable tuning flights, 3-D RMS): **2.86 cm**; keep-best: round 2 (2.27 cm).

| scenario | file | attempt | gate | crashed | floor | 3-D RMS cm | used |
|---|---|---|---|---|---|---|---|
| A1 | A1.csv | 1 | ok | False | False | 2.92 | yes |
| A8 | A8.csv | 1 | ok | False | False | 3.26 | yes |
| A4 | A4.csv | 1 | ok | False | False | 2.06 | yes |
| CIRCLE | CIRCLE.csv | 1 | ok | False | False | 3.28 | yes |
| FIG8 | FIG8.csv | 1 | ok | False | False | 2.58 | yes |

Test flights (not used for the update): {}

beta (log-factors) after the fit: [0.0, 0.0, 1.0427, -1.2825, 0.0]
theta flown (factor to the default gains): {'Pxy': 1.1697, 'Pz': 0.9171, 'Dxy': 0.7555, 'Dz': 1.331, 'Iz': 1.331, 'KRxy': 1.0435, 'KRz': 0.8324, 'Kwxy': 1.2494, 'Kwz': 0.8919, 'KIxy': 0.7599}
theta of the next round (factor to this round): {'Pxy': 0.9008, 'Pz': 1.1, 'Dxy': 0.945, 'Dz': 0.9223, 'Iz': 1.1, 'KRxy': 0.9803, 'KRz': 0.9, 'Kwxy': 0.9785, 'Kwz': 0.9422, 'KIxy': 0.9987}
gain-limit hits per gain (of 51 evaluations): {'Pxy': 22, 'Pz': 41, 'Dxy': 0, 'Dz': 20, 'Iz': 37, 'KRxy': 0, 'KRz': 21, 'Kwxy': 0, 'Kwz': 0, 'KIxy': 0}

## Safety preview of the next gain set (frsim, fitted beta, 2 noise seeds; never changes the gains)

```
PREVIEW PASSED
predicted 3-D RMS (mean over the 5 tuning scenarios and 2 seeds): new set 4.69 cm, best flown set 5.51 cm (52 s)
  A1      new: 13.0 cm | 11.2 cm                    best: 14.6 cm | 18.1 cm
  A8      new: 3.1 cm | 2.9 cm                      best: 3.4 cm | 2.7 cm
  CIRCLE  new: 3.6 cm | 2.7 cm                      best: 3.4 cm | 2.5 cm
  FIG8    new: 3.6 cm | 3.0 cm                      best: 3.4 cm | 2.8 cm
  A4      new: 1.8 cm | 2.2 cm                      best: 1.9 cm | 2.3 cm
```

Desk time of this command: 2915 s (ingest 2 s, fit 1232 s, tune 1626 s).
