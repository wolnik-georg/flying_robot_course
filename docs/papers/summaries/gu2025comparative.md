# gu2025comparative — Learning uncertainties online for quadrotor flight control: a comparative study

Gu, Zhao, Rizzo. *Journal of Intelligent & Robotic Systems* 111:98 (2025), doi:10.1007/s10846-025-02305-5. PDF: `../gu2025comparative.pdf`. Written 2026-11-30 from the PDF.

**Role in the thesis:** a systematic comparison that already exists (Ch1, Ch2 "Comparisons that do exist"); the example of automatic tuning for fairness (Ch2 §2.9); the estimator failure cases behind the output guard (Ch3). Not a downwash or multi-robot paper.

## What they do
- One framework: a nominal geometric controller (gains K_p, K_v, K_r, K_ω) plus a swappable online residual-learning module that estimates a lumped force and torque (f̂_a, τ̂_a); labels come from the measured state through the discrete dynamics (Algorithm 1, `CalculateLabel`).
- Four estimators compared: extreme learning machine (ELM), radial-basis-function network (RBFNN), echo state network (ESN), Gaussian process (GP).
- Metrics: (i) estimation accuracy, (ii) tracking performance, (iii) computation time against a 200 Hz (5 ms) control step.
- Fairness: "To ensure a fair comparison, we employed BO to tune the hyperparameters of all parametric models"; BO is used "thereby eliminating manual bias in configuration". The BO tunes the **estimators' hyperparameters**, not the controller gains.

## Evidence type
- Learning tests on simulated data sets made in MATLAB (T_s = 0.02 s, buffer N_b = 50, 50 seeds), two scenarios: periodic wind and ground effect.
- Closed-loop tracking in simulation (12.5 s, T_s = 0.02 s).
- "Hardware experiments" = the learning modules **and** the gym-pybullet-drones simulator executed on an NVIDIA Jetson Orin NX (16 GB) to check real-time compliance. **No physical vehicle is flown.**

## Results (as the paper states them)
- Abstract: GPs most accurate but need approximations for real time; ELMs and RBFNNs fast but sensitive to initialisation; ESNs the best balance.
- In simulation the RBFNN controller "encountered instability and crashes" under periodic wind (Fig. 7(b)); an ELM was unstable under ground effect (landing). The authors attribute it as "may be attributed" to random input-to-hidden weight initialisation.
- On the Jetson, all models except GP meet the 200 Hz requirement.

## Careful with
- "Hardware" ≠ flight. Cite as simulation plus embedded-timing evidence (Ch2 already does so).
- The BO tuning is of estimator hyperparameters; the nominal controller gains are common to all methods.
