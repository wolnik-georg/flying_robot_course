# Simulator fit and downwash model: extension

Extension to the [main file](SUMMARY_SIM_FIT_DOWNWASH_2026-12-14.md), which holds Eqs. (1)–(8) and the list of papers.

---

## 1. Differences to DiffCoTune

Compared: [Krishna et al. 2025], variant Split-Alternate.

Basis of the reason:

- **M** = measured in a test
- **A** = argument without a test
- **D** = project decision

### Simulator and fit

| element | [Krishna et al. 2025] | ours | why | basis |
|---|---|---|---|---|
| simulator numbers | link masses; gear ratio, joint friction | thrust gain, motor lag, RPM delay, $s_{dw}$, $s_{pl}$ | the unknown here is the downwash; the mass is measured | A |
| which are fitted | all | only $s_{dw}$, $s_{pl}$ | when thrust gain, motor lag and RPM delay were fitted too, the fit gave an impossible thrust gain (0.71 against 1.01–1.16 measured); the tuning with this simulator then pushed the gains towards oscillation of the real vehicle | M |
| flights per round | one flight of one task | one flight in each of five scenarios, equal weight | one gain set must work in all scenarios | A |

### Tuning step

| element | [Krishna et al. 2025] | ours | why | basis |
|---|---|---|---|---|
| tuning cost | squared error of the full state | squared position error + attitude error | with the cost of [Krishna et al. 2025] the tracking error grew from 18.2 to 30.8 cm over six rounds (in simulation) | M |
| sensor noise | not stated | simulated sensor noise (gyroscope, motion capture) in the tuning, two fixed random sequences per round | in a test in simulation, gains tuned without sensor noise flew well only in the simulator without noise and failed in the simulator with noise | D |
| when to stop | at most 50 updates; stop when the cost changes by less than 10⁻³ or rises; last point used | all 50 updates, no early stop; best of 51 points used | their threshold is absolute and our costs are small, so it can stop after very few updates; the best point is never worse than the last | A |
| learning rate | not stated | 0.01, Adam restarted in every fit and tuning | [Krishna et al. 2025] give no value | A |
| limit per round | none | ±10 % per gain | two steps of ±25 % made the real vehicle oscillate | M |
| tuned numbers | all controller parameters | ten gains; $x$ and $y$ share one value | choice of the study | A |

### Rounds

| element | [Krishna et al. 2025] | ours | why | basis |
|---|---|---|---|---|
| number of rounds | five | ten | project decision; the same number as in DiffTune [Cheng et al. 2024], which tunes a real quadrotor in ten trials | D |

[Krishna et al. 2025] test a cart-pole, a two-legged and a four-legged robot; no flying robot.

---

## 2. The fit as an optimisation problem

### What is fitted

- **Only $s_{dw}$ and $s_{pl}$ are fitted.**
- [Krishna et al. 2025] fit physical model parameters: link masses, gear ratio, joint friction.
- Thrust gain, motor lag and RPM delay are frozen. When they were fitted too, the thrust gain went to 0.71 although 1.01–1.16 was measured on flights, and the simulator started to oscillate only at much higher gains than the real vehicle, so the tuning pushed the gains towards oscillation of the real vehicle.

### The optimisation problem

$$\psi^{*} = \arg\min_{\psi}\ J_{fit}(\psi) \quad \text{subject to} \quad x_{k+1} = f(x_k, u_k; \psi), \qquad u_k = \pi(x_k; \theta_l), \qquad k = 0, 1, \ldots \qquad (9)$$

**Symbols**

- $x_k$: complete state of the simulation at step $k$ (vehicle, motors, sensors, estimator, controller memory)
- $f$: one simulator step of 1 ms
- $\pi$: the controller
- $u_k$: its motor commands
- $\theta_l$: the gains flown in this round, fixed during the fit
- $\psi^{*}$: the fitted values
- $J_{fit}$: cost, Eq. (8)
- $\psi$: Eq. (7)

**Details**

- **Source:** [Krishna et al. 2025], Eq. 8 (first sub-problem of "Split-Alternate"), with $\psi$ in the place of their model parameters $\beta$.
- The two scales do not appear in the cost (8). They act inside the simulator; the cost sees only the resulting flight.
- $f$ contains Eqs. (1)–(6). $\psi$ enters it only through $s_{dw}$ in Eq. (2) and $s_{pl}$ in Eq. (4).
- Solved with the Adam optimiser (learning rate 0.01, 50 updates); the gradient comes from the automatic differentiation of PyTorch through the whole simulated flight.

**Form in the paper**

[Krishna et al. 2025], page 3, Section IV-B, Eq. 8:

$$\beta_{l+1} = \arg\min_{\beta}\ J^{sysId}\big(\theta_l, \beta, \lbrace x_t^{sys}\rbrace _l\big) \quad \text{s.t.} \quad x_{t+1} = f(x_t, u_t; \beta),\ \ u_t = \pi(x_t; \theta_l)$$

| paper | ours |
|---|---|
| $\beta$, $\beta_{l+1}$ | $\psi$, $\psi^{*}$ |
| $J^{sysId}$ | $J_{fit}$ |
| time index $t$ | $k$ |
| $f$, $\pi$, $u$, $x$, $\theta_l$ | same symbols |

---

## 3. Symbols and details of Eqs. (1)–(8) of the main file

### Overview: our additions to the paper equations

| addition | equation | why it is needed |
|---|---|---|
| no relative attitude in the input | (1) | as [Shi et al. 2022] in their experiments: they use the relative position and velocity only (6 numbers) |
| vertical force only, no torque from the network | (2) | as [Shi et al. 2022] in their experiments: their Eq. 9 lists force and torque, but they train only the vertical force (the torque and the horizontal force are small in their data) |
| factor $g/1000$ | (2) | the network gives the force in grams; the factor converts it to newtons |
| scale $s_{dw}$ | (2) | correction factor, fitted in every round to the real flights |
| gate $\gamma$ | (3) | switches the network off when the upper vehicle is not close above; limits from the Neural-Swarm part of the Crazyswarm2 simulator |
| a second model for the torque | (4), (5) | the network gives no torque, but our flights show one: in A4 the motors had to produce 1300–2450 µN m of pitch torque under the upper vehicle, against about 400 µN m outside the jet. In a test of 28 October 2026 a simulation with the vertical force alone gave 0.3 cm horizontal error in A4, with the torque 5.1 cm; the real flight had 10.2 cm |
| scale $s_{pl}$ | (4) | correction factor for the torque, fitted in every round |
| mean over five scenarios | (8) | one gain set must work in all scenarios; [Krishna et al. 2025] use one flight |

A4: scenario in which the lower vehicle moves 1.2 m forward and back, 0.125 m beside the upper vehicle, which hovers 0.4 m higher.

### (a) Relative state

Equation: [Eq. (1) of the main file](SUMMARY_SIM_FIT_DOWNWASH_2026-12-14.md#a-relative-state)

**Symbols**

- $\Delta p$, $\Delta v$: position and velocity of the upper vehicle relative to the lower one
- $p$, $v$: position (m) and velocity (m/s) of the lower, simulated vehicle, world frame, $z$ up
- $p_{top}$, $v_{top}$: the same for the upper vehicle

**Form in the paper**

[Shi et al. 2022], page 3, text before Eq. 2: the relative state between robot $i$ and robot $j$ is, as an example, $x^{(ij)} = [ p^{(j)} - p^{(i)};\ v^{(j)} - v^{(i)};\ \ldots ]$, with a relative attitude term in the place of the dots, which we do not use.

| paper | ours |
|---|---|
| robot $i$ | the lower, simulated vehicle |
| robot $j$ | the upper vehicle ("top") |
| $p^{(j)} - p^{(i)}$, $v^{(j)} - v^{(i)}$ | $\Delta p$, $\Delta v$ |

### (b) Force

Equation: [Eqs. (2) and (3) of the main file](SUMMARY_SIM_FIT_DOWNWASH_2026-12-14.md#b-force)

**Symbols**

- $F_{dw}$: vertical force on the lower vehicle (N, negative = down)
- $s_{dw}$: downwash scale (no unit)
- $g = 9.81$ m/s², $g/1000$ converts grams to newtons
- $\phi_S$, $\phi_G$, $\rho$: the three parts of the network
- $\gamma$: 1 when the upper vehicle counts, else 0
- $p_z$, $v$: own height and velocity

**Details**

- One network, trained together. $\phi_S$ turns the relative state of the upper vehicle into 20 numbers. $\phi_G$ does the same for the floor (own height and velocity). $\rho$ turns their sum into the force in grams.

**Form in the paper**

[Shi et al. 2022], page 6, Eq. 9:

$$\begin{bmatrix} f_a^{\mathcal{I}(i)}\big(r^{(i)}_{type_1}, \cdots, r^{(i)}_{type_K}\big) \cr \tau_a^{\mathcal{I}(i)}\big(r^{(i)}_{type_1}, \cdots, r^{(i)}_{type_K}\big) \end{bmatrix} \approx \rho_{\mathcal{I}(i)}\left(\sum_{k=1}^{K}\ \sum_{x^{(ij)} \in r^{(i)}_{type_k}} \phi_{\mathcal{I}(j)}\big(x^{(ij)}\big)\right) := \begin{bmatrix} \hat f_a^{(i)} \cr \hat\tau_a^{(i)} \end{bmatrix}$$

and its example for one large robot next to two small robots and the environment (Example 3, same page): $\rho_{large}\big(\phi_{small}(x^{(31)}) + \phi_{small}(x^{(32)}) + \phi_{env}(x^{(34)})\big)$.

| paper | ours |
|---|---|
| $\rho_{\mathcal{I}(i)}$ | $\rho$ |
| $\phi_{\mathcal{I}(j)}$ for a neighbouring vehicle ($\phi_{small}$ in Example 3) | $\phi_S$ |
| $\phi_{\mathcal{I}(j)}$ for the environment ($\phi_{env}$ in Example 3) | $\phi_G$ |
| $x^{(ij)}$ for the upper vehicle | $(\Delta p, \Delta v)$ |
| $x^{(ij)}$ for the environment | $(-p_z, -v)$ |
| $\hat f_a^{(i)}$: force, three components | $F_{dw}$: vertical component only |
| $\hat\tau_a^{(i)}$: torque | not used |
| – | $s_{dw}$, $g/1000$ and $\gamma$ are ours |

Eq. (3) has no paper form.

### (c) Lift loss of a rotor in the jet of the upper vehicle

Equation: [Eq. (4) of the main file](SUMMARY_SIM_FIT_DOWNWASH_2026-12-14.md#c-lift-loss-of-a-rotor-in-the-jet-of-the-upper-vehicle)

**Symbols**

- $\delta F_j$: lift loss of rotor $j = 1 \ldots 4$ of the lower vehicle as used in the simulator (N, negative = lost), the input of Eq. (5)
- $s_{pl}$: plume scale (no unit), fitted, Eq. (7)
- $\Delta f_{p_j}$: change of the thrust of propeller $j$ in the model of [Jain et al. 2019] (N)
- $z$, $r$: vertical (axial) and horizontal (radial) distance of this propeller from the upper vehicle (m)
- $z_0$: virtual origin of the jet (m), the height from which the jet appears to spread
- $\sigma(z)$: width (standard deviation) of the Gaussian profile at the distance $z$, growing linearly with $z$
- $T$: thrust of one propeller of the upper vehicle (N)
- $\rho_{air}$: air density
- $A_p$: propeller disk area
- $\sqrt{T/(2\rho_{air}A_p)}$: air speed in the propeller plane (momentum theory)
- $L$: vehicle size, twice the arm length (m)
- $\omega_{p_j}$: rotation speed of propeller $j$ (rad/s)
- $b_v$: thrust decay coefficient
- $c_{ax}$: axial constant (no unit)
- $c_{rad}$: radial decay rate (no unit)
- $b_v$, $c_{ax}$, $c_{rad}$ and $z_0$ are identified from experiments in [Jain et al. 2019]

**Details**

- Notation of [Jain et al. 2019], with three changes: the propeller index $j$ is their $i$, $\rho_{air}$ is their $\rho$, and $\sigma(z)$ rewrites their exponent $-c_{rad} r^2/(z - z_0)^2$.
- [Jain et al. 2019] state the model for the established jet, $z \gt 3L$.
- The lift loss is zero when the upper vehicle is not above.
- The simulator evaluates a local form of this model with three numbers fitted on our flights.

**Form in the paper**

[Jain et al. 2019], page 2, Section II-A, Eqs. 1 and 2 (air speed in the jet):

$$V_{max}(z) = \sqrt{\frac{T}{2\rho A_p}}\ \frac{c_{ax} L}{(z - z_0)}$$

$$V(z, r) = V_{max}(z) \exp\left(-c_{rad}\left(\frac{r}{z - z_0}\right)^{2}\right)$$

[Jain et al. 2019], page 3, Section II-C, Eq. 6 (change of the thrust of a propeller in the oncoming air speed $v_{on}$):

$$\Delta f_{pi}(\omega_{pi}, v_{on}) = - b_v v_{on} \omega_{pi}^{2}$$

Eq. (4) of the main file is Eq. 6 with $v_{on} = V(z, r)$ of Eq. 2 and $V_{max}$ of Eq. 1 written out.

| paper | ours |
|---|---|
| $\Delta f_{pi}$ | $\Delta f_{p_j}$ |
| $\omega_{pi}$ | $\omega_{p_j}$ |
| propeller index $i$ | $j$ |
| $\rho$ (density of air) | $\rho_{air}$ |
| $v_{on}$ | $V(z, r)$, inserted |
| $\exp\big(-c_{rad} (r/(z - z_0))^2\big)$ | $\exp\big(-r^2/(2\sigma(z)^2)\big)$ with $\sigma(z) = (z - z_0)/\sqrt{2 c_{rad}}$ |
| $T$, $A_p$, $c_{ax}$, $L$, $z$, $z_0$, $r$, $c_{rad}$, $b_v$ | same symbols |
| – | $s_{pl}$ and $\delta F_j$ are ours |

### (d) Torque from the four lift losses

Equation: [Eq. (5) of the main file](SUMMARY_SIM_FIT_DOWNWASH_2026-12-14.md#d-torque-from-the-four-lift-losses)

**Symbols**

- $\tau_{pl}$: torque on the lower vehicle in its body frame (N m): roll, pitch, yaw
- $(x_j, y_j)$: position of rotor $j$ in the body frame
- $\delta F_j$: lift loss of rotor $j$ from Eq. (4), one value per rotor, each with its own distances $z$, $r$ to the upper vehicle

**Details**

- From (c) to (d): Eq. (4) is evaluated four times, once per rotor. A rotor closer to the axis of the jet loses more lift; the difference between the rotors gives the torque.
- Left out: the frame drag of [Jain et al. 2019], Eqs. 3–4. It was 2–3 % of the torque in a fit of the complete model on our data.
- Roll and pitch only. [Gielis et al. 2023] measure these as the clearest effects after the vertical force (Sec. 4.3), and yaw torque and side forces as dominated by noise (Sec. 4.1).

**Form in the paper**

[Jain et al. 2019], page 3, Section II-C, Eq. 8:

$$T_P = \sum_{i=1}^{n} (r_i - r) \times (z_B) \Delta f_{pi}$$

Eq. (5) of the main file is this cross product written in components, for $n = 4$: with $r_i - r = (x_j, y_j, 0)$ and $z_B = (0, 0, 1)$ in the body frame, $(x_j, y_j, 0) \times (0, 0, 1) \delta F_j = (y_j \delta F_j,\ -x_j \delta F_j,\ 0)$.

| paper | ours |
|---|---|
| $T_P$ | $\tau_{pl}$ |
| $r_i - r$: position of propeller $i$ relative to the centre of mass | $(x_j, y_j, 0)$ |
| $z_B$: body $z$ axis | $(0, 0, 1)$ in the body frame |
| $\Delta f_{pi}$ | $\delta F_j$ (with the factor $s_{pl}$, Eq. (4)) |
| $n$ | 4 |

### (e) Entry into the motion

Equation: [Eq. (6) of the main file](SUMMARY_SIM_FIT_DOWNWASH_2026-12-14.md#e-entry-into-the-motion)

**Symbols**

- $m$: mass
- $a$: acceleration, world frame
- $e_z$: unit vector up
- $z_b$: body $z$ axis in the world frame
- $F_i$: thrust of motor $i$ (N)
- $F_{drag}$: air drag (N)
- $J$: inertia matrix
- $\omega$: body rates (rad/s)
- $\tau_{mot}$: motor torque (N m)
- $F_{dw}$ from Eq. (2)
- $\tau_{pl}$ from Eq. (5)

**Details**

- All other numbers (mass, inertia, motors, drag) are fixed.

**Form in the paper**

None: standard equations.

### (f) Fitted numbers

Equation: [Eq. (7) of the main file](SUMMARY_SIM_FIT_DOWNWASH_2026-12-14.md#f-fitted-numbers)

**Symbols**

- $\psi = (\psi_1, \psi_2)$: the two numbers the fit changes
- $s_{dw}$: scale of the force, Eq. (2)
- $s_{pl}$: plume scale, Eq. (4)

**Details**

- The two scales are correction factors, not physical constants.

**Form in the paper**

None: Eq. (7) is ours.

### (g) Cost

Equation: [Eq. (8) of the main file](SUMMARY_SIM_FIT_DOWNWASH_2026-12-14.md#g-cost)

**Symbols**

- $p, v, q, \omega$: simulated position, velocity, attitude quaternion and body rates
- superscript $log$: the same from the real flight
- $t$: time from the start of the scenario
- $T_s$: its duration
- $\lVert\cdot\rVert$: Euclidean norm
- $\psi$ from Eq. (7)

**Form in the paper**

[Krishna et al. 2025], page 2, Section III, Eq. 3:

$$J^{sysId}\big(\theta, \beta, \lbrace x_t^{sys}\rbrace \big) := \frac{1}{T}\sum_{t=1}^{T} \lVert x_t - x_t^{sys} \rVert_2^2$$

| paper | ours |
|---|---|
| $J^{sysId}$ | $J_{fit}$ |
| $\beta$ (model parameters) | $\psi$ |
| $x_t$ (state of the model) | $p, v, q, \omega$, written out |
| $x_t^{sys}$ (state of the real system) | $p^{log}, v^{log}, q^{log}, \omega^{log}$ |
| $\frac{1}{T}\sum_{t=1}^{T}$ | mean over $0 \lt t \le T_s$ |
| – | the mean over the scenarios is ours |
