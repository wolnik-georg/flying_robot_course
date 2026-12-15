# Simulator fit and downwash model: summary with sources

**Papers**

- **[Shi et al. 2022]** "Neural-Swarm2: Planning and Control of Heterogeneous Multirotor Swarms using Learned Interactions", IEEE Transactions on Robotics, 2022. Paper and authors' code (github.com/aerorobotics/neural-swarm).
- **[Jain et al. 2019]** "Modeling of aerodynamic disturbances for proximity flight of multirotors", ICUAS 2019.
- **[Gielis et al. 2023]** "Modeling Aggregate Downwash Forces for Dense Multirotor Flight", arXiv 2312.03488, 2023.
- **[Krishna et al. 2025]** "DiffCoTune: Differentiable Co-Tuning for Cross-domain Robot Control", arXiv 2505.24068, 2025.
- **[Cheng et al. 2024]** "DiffTune: Autotuning Through Autodifferentiation", IEEE Transactions on Robotics, 2024.

## 1. The fit end to end

```
  psi (two numbers)
   |  Eq. (7)
   v
  scales s_dw, s_pl
   |
   v
  +-- simulated flight of each scenario: one step every 1 ms ---------------------------------+
  |                                                                                           |
  |  x_k --+--> controller --> motors ------------- F_i --------------+                       |
  |        |    flown gains                                           v                       |
  |        |                                                       motion, Eq. (6) --> x_k+1  |
  |        |                                                          ^                       |
  |        +--> downwash, Eqs. (1)-(5) ------------- F_dw, tau_pl ----+                       |
  |             true state, path of the upper vehicle                                         |
  +-------------------------------------------------------------------------------------------+
   |
   v
  cost J_fit, Eq. (8)   <--   real flight
   |
   v
  gradient --> new psi --> back to the top     (51 passes; the lowest cost is kept)
```

- **Input:** the five real flights of the round, the gains they were flown with, the scales of the round before.
- **Output:** the scales with the lowest cost. They are used in the tuning step of the same round.
- **Two paths from $x_k$ meet in the motion.** Controller path: the controller and the motors give the motor forces $F_i$. Downwash path: the true state and the path of the upper vehicle give $F_{dw}$ and $\tau_{pl}$ (Section 2).
- **The motion only adds them**, Eq. (6): $F_{dw}$ is added to the motor thrust in the force equation, $\tau_{pl}$ to the motor torque in the torque equation. The downwash does not change the motor forces themselves.

## 2. Downwash in one simulator step

### (a) Relative state

$$\Delta p = p_{top} - p, \qquad \Delta v = v_{top} - v \qquad (1)$$

- **Source:** [Shi et al. 2022], relative state $x^{(ij)}$, the input of their Eq. 9.
- Symbols, details and steps from the paper: [extension, (a)](SUMMARY_SIM_FIT_DOWNWASH_EXTENSION_2026-12-14.md#a-relative-state).

### (b) Force

$$F_{dw} = s_{dw} \frac{g}{1000}\ \rho\big(\phi_G(-p_z, -v) + \gamma \phi_S(\Delta p, \Delta v)\big) \qquad (2)$$

$$\gamma = 1 \ \text{ if } \Delta p_z \gt 0,\ |\Delta p_x| \lt 0.2\ \mathrm{m},\ |\Delta p_y| \lt 0.2\ \mathrm{m},\ |\Delta v_x| \lt 1.5\ \mathrm{m/s}; \quad \gamma = 0 \text{ otherwise} \qquad (3)$$

- **Source, Eq. (2):** [Shi et al. 2022], Eq. 9. Vertical force only, as in [Shi et al. 2022].
- **Source, Eq. (3):** limits from the Neural-Swarm part of the Crazyswarm2 simulator (`neuralswarm.py`).
- Symbols, details and steps from the paper: [extension, (b)](SUMMARY_SIM_FIT_DOWNWASH_EXTENSION_2026-12-14.md#b-force).

### (c) Lift loss of a rotor in the jet of the upper vehicle

$$\delta F_j = s_{pl} \Delta f_{p_j}, \qquad \Delta f_{p_j} = - \underbrace{b_v \omega_{p_j}^{2} \sqrt{\frac{T}{2\rho_{air} A_p}}\ c_{ax} L}_{\text{strength}}\ \underbrace{\frac{1}{z - z_0}}_{\text{height}}\ \underbrace{\exp\left(-\frac{r^{2}}{2 \sigma(z)^{2}}\right)}_{\text{width}}, \qquad \sigma(z) = \frac{z - z_0}{\sqrt{2 c_{rad}}} \qquad (4)$$

- **Source of $\Delta f_{p_j}$:** [Jain et al. 2019], Eqs. 1 and 2 (air speed in the jet) put into [Jain et al. 2019], Eq. 6 (lost thrust of a propeller in this air speed). The jet is Gaussian across and weaker with distance. The factor $s_{pl}$ is ours; their model has no such factor.
- Symbols, details and steps from the paper: [extension, (c)](SUMMARY_SIM_FIT_DOWNWASH_EXTENSION_2026-12-14.md#c-lift-loss-of-a-rotor-in-the-jet-of-the-upper-vehicle).

### (d) Torque from the four lift losses

$$\tau_{pl} = \sum_{j=1}^{4}\big(y_j \delta F_j,\ -x_j \delta F_j,\ 0\big)^{\top} \qquad (5)$$

- **Source:** [Jain et al. 2019], Eq. 8 (lever arm × lost lift), unchanged.
- Symbols, details and steps from the paper: [extension, (d)](SUMMARY_SIM_FIT_DOWNWASH_EXTENSION_2026-12-14.md#d-torque-from-the-four-lift-losses).

### (e) Entry into the motion

$$m a = -m g e_z + z_b \sum_{i=1}^{4} F_i + F_{dw} e_z + F_{drag}, \qquad J \dot\omega = \tau_{mot} + \tau_{pl} - \omega \times J\omega \qquad (6)$$

- **Source:** standard rigid-body equations (Newton and Euler). $F_{dw}$ and $\tau_{pl}$ enter as external force and torque.
- Symbols, details and steps from the paper: [extension, (e)](SUMMARY_SIM_FIT_DOWNWASH_EXTENSION_2026-12-14.md#e-entry-into-the-motion).

## 3. The fit

### (f) Fitted numbers

$$s_{dw} = 1.185 e^{\psi_1}, \qquad s_{pl} = 1.4 e^{\psi_2} \qquad (7)$$

- **Source:** ours. The exponential keeps both scales positive.
- Symbols, details and steps from the paper: [extension, (f)](SUMMARY_SIM_FIT_DOWNWASH_EXTENSION_2026-12-14.md#f-fitted-numbers).

### (g) Cost

$$J_{fit}(\psi) = \underset{\text{scenarios}}{\mathrm{mean}}\ \ \underset{0 \lt t \le T_s}{\mathrm{mean}}\Big[ \lVert p - p^{log}\rVert^2 + \lVert v - v^{log}\rVert^2 + \lVert q - q^{log}\rVert^2 + \lVert \omega - \omega^{log}\rVert^2 \Big] \qquad (8)$$

- **Source:** [Krishna et al. 2025], Eq. 3: mean squared difference between the simulated and the real state. The order "first fit the simulator, then tune the gains" is [Krishna et al. 2025], Eq. 8 ("Split-Alternate").
- Symbols, details and steps from the paper: [extension, (g)](SUMMARY_SIM_FIT_DOWNWASH_EXTENSION_2026-12-14.md#g-cost).

## 4. More in the extension

- Full list of the differences between our method and [Krishna et al. 2025], each with its reason: [extension, Section 1](SUMMARY_SIM_FIT_DOWNWASH_EXTENSION_2026-12-14.md#1-differences-to-diffcotune).
- The fit as an optimisation problem, Eq. (9): [extension, Section 2](SUMMARY_SIM_FIT_DOWNWASH_EXTENSION_2026-12-14.md#2-the-fit-as-an-optimisation-problem).
- The steps from the paper equations to Eqs. (1)–(9) are in the extension, Section 3. All nine equations were checked with SymPy (open-source computer algebra): [`check_summary_derivations.py`](check_summary_derivations.py), 40 checks, all pass.
