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

**From the paper to Eq. (9)**

*Paper equation.* [Krishna et al. 2025], page 3, Section IV-B, Eq. 8, the first sub-problem of "Split-Alternate" in tuning iteration $l$:

$$\beta_{l+1} = \arg\min_{\beta}\ J^{sysId}\big(\theta_l, \beta, \lbrace x_t^{sys}\rbrace _l\big) \quad \text{s.t.} \quad x_{t+1} = f(x_t, u_t; \beta),\ \ u_t = \pi(x_t; \theta_l)$$

*Step 1: rename.* Model parameters $\beta \to \psi$, solution $\beta_{l+1} \to \psi^{*}$, cost $J^{sysId} \to J_{fit}$ of Eq. (8), time index $t \to k$:

$$\psi^{*} = \arg\min_{\psi}\ J_{fit}(\psi) \quad \text{subject to} \quad x_{k+1} = f(x_k, u_k; \psi), \qquad u_k = \pi(x_k; \theta_l)$$

*Step 2: state the range of the index.* $k = 0, 1, \ldots$ over the simulated flight.

*Result.* This is Eq. (9). Nothing is added to the paper equation.

| paper | ours |
|---|---|
| $\beta$, $\beta_{l+1}$ | $\psi$, $\psi^{*}$ |
| $J^{sysId}$ | $J_{fit}$ |
| time index $t$ | $k$ |
| $f$, $\pi$, $u$, $x$, $\theta_l$ | same symbols |

### How the two fitted numbers reach the cost

Eq. (8) shows no $\psi$, but every simulated state in it depends on $\psi$. The chain, for one scenario:

```
  psi --Eq. (7)--> s_dw, s_pl ----+--------------+--------------+----------- ...
                                  |              |              |
                                  v              v              v
                        x_0 --> step 0 --> x_1 --> step 1 --> x_2 --> step 2 --> x_3 ...
                                           |               |               |
                                           v               v               v
                        logged flight --> compare         compare         compare
                                           |               |               |
                                           +---------------+---------------+--> J_fit, Eq. (8)
```

**1. One step.** The controller path and the downwash path both read $x_k$; the scales act in the downwash path only:

$$x_{k+1} = f\big(x_k,\ \pi(x_k; \theta_l);\ \psi\big)$$

| path in the step | reads | contains $\psi$ |
|---|---|---|
| controller, motors | $x_k$, gains $\theta_l$ | not directly; only through $x_k$ |
| downwash, Eqs. (1)–(5) | $x_k$, path of the upper vehicle | directly: $s_{dw}$ in Eq. (2), $s_{pl}$ in Eq. (4) |

**2. Many steps.** The start state $x_0$ does not depend on $\psi$. Every later state does, because each step uses the scales and the state before it:

$$x_1 = x_1(\psi), \qquad x_2 = f\big(x_1(\psi),\ \pi(x_1(\psi); \theta_l);\ \psi\big) = x_2(\psi), \qquad \ldots, \qquad x_k = x_k(\psi)$$

**3. The cost.** $p$, $v$, $q$, $\omega$ are parts of $x_k$. Eq. (8) with the dependence written out:

$$J_{fit}(\psi) = \underset{\text{scenarios}}{\mathrm{mean}}\ \ \underset{0 \lt t_k \le T_s}{\mathrm{mean}}\Big[ \lVert p_k(\psi) - p_k^{log}\rVert^2 + \lVert v_k(\psi) - v_k^{log}\rVert^2 + \lVert q_k(\psi) - q_k^{log}\rVert^2 + \lVert \omega_k(\psi) - \omega_k^{log}\rVert^2 \Big]$$

So $J_{fit}$ is one function of $\psi$: Eq. (7), then all simulator steps, then Eq. (8).

**4. The gradient.** The whole chain is computed with PyTorch, which then applies the chain rule through all steps:

$$\frac{dJ_{fit}}{d\psi} = \sum_k \frac{\partial J_{fit}}{\partial x_k} \frac{dx_k}{d\psi}, \qquad \frac{dx_{k+1}}{d\psi} = \underbrace{\frac{\partial x_{k+1}}{\partial x_k} \frac{dx_k}{d\psi}}_{\text{through the state: both paths}} + \underbrace{\frac{\partial f}{\partial \psi}}_{\text{direct: the two scales}}$$

**5. The update.** One pass of the fit:

```
  psi --> simulate the five flights --> J_fit --> gradient dJ_fit/dpsi --> Adam --> new psi
   ^                                                                                  |
   +----------------------------------------------------------------------------------+
```

50 updates give 51 values of $\psi$; the one with the lowest $J_{fit}$ is kept.

**Example.** If $s_{dw}$ is too small, the simulated force is too weak and the simulated vehicle loses less height under the upper vehicle than the real one. This height difference raises $J_{fit}$. The gradient then shows that a larger $\psi_1$ lowers $J_{fit}$, and Adam raises $\psi_1$.

---

## 3. Symbols, details and derivation of Eqs. (1)–(8) of the main file

Each entry below ends with a block "From the paper to Eq. (n)": the paper equations as printed, the steps, and the result.

**Machine check of the steps.** Every equation, (1) to (9), is checked symbolically with SymPy (open-source computer algebra) in [`check_summary_derivations.py`](check_summary_derivations.py):

| equation | checked |
|---|---|
| (1) | the relative state of the paper, with the lower and the upper vehicle inserted, equals $(\Delta p, \Delta v)$ |
| (2) | Eq. 9 of the paper with two inputs has two terms, as Example 3; the environment input; grams to newtons; with gate = 1 and $s_{dw} = 1$ the result is the paper form |
| (3) | the gate is 1 when all four conditions hold and 0 when any one of them fails |
| (4) | Eq. 1 into Eq. 2; the air speed into Eq. 6; the exponent identity with $\sigma(z)$; the main-file form equals the combined paper equations; with $s_{pl} = 1$ it is the paper model |
| (5) | the cross product; the component form equals Eq. 8 of the paper for four rotors; the rotor heights drop out; the yaw component is zero |
| (6) | the equations differ from those without downwash by $F_{dw} e_z$ and $\tau_{pl}$ only |
| (7) | both scales are positive for every $\psi$; $\psi = 0$ gives the start values |
| (8) | the squared norm of the state equals the sum of its four parts; the mean over time; equal weight of the five scenarios |
| (9) | Eq. 8 of the paper with $\beta \to \psi$, $t \to k$ is our equation |

### Overview: our additions to the paper equations

| addition | equation | why it is needed |
|---|---|---|
| no relative attitude in the input | (1) | as [Shi et al. 2022] in their experiments: they use the relative position and velocity only (6 numbers) |
| vertical force only, no torque from the network | (2) | as [Shi et al. 2022] in their experiments: their Eq. 9 lists force and torque, but they train only the vertical force (the torque and the horizontal force are small in their data) |
| factor $g/1000$ | (2) | the network gives the force in grams; the factor converts it to newtons |
| scale $s_{dw}$ | (2) | correction factor, fitted in every round to the real flights |
| gate $\gamma$ | (3) | switches the network off when the upper vehicle is not close above; limits from the Neural-Swarm part of the Crazyswarm2 simulator |
| scale $s_{pl}$ | (4) | correction factor for the torque, fitted in every round |
| mean over five scenarios | (8) | one gain set must work in all scenarios; [Krishna et al. 2025] use one flight |

### (a) Relative state

Equation: [Eq. (1) of the main file](SUMMARY_SIM_FIT_DOWNWASH_2026-12-14.md#a-relative-state)

**Symbols**

- $\Delta p$, $\Delta v$: position and velocity of the upper vehicle relative to the lower one
- $p$, $v$: position (m) and velocity (m/s) of the lower, simulated vehicle, world frame, $z$ up
- $p_{top}$, $v_{top}$: the same for the upper vehicle

**From the paper to Eq. (1)**

*Paper equations.* [Shi et al. 2022], page 3, subsection B "Heterogeneous Swarm Dynamics", the relative state between robot $i$ and robot $j$ in general ("e.g."), with the rotation matrices $R$ of the two robots:

$$x^{(ij)} = [ p^{(j)} - p^{(i)};\ v^{(j)} - v^{(i)};\ R^{(i)} R^{(j)\top} ]$$

[Shi et al. 2022], page 11, Section VII-B, the relative state used in their experiments:

$$x^{(ij)} = [ p^{(j)} - p^{(i)};\ v^{(j)} - v^{(i)} ] \in \mathbb{R}^6$$

*Step 1: take the form of the experiments.* The attitude term $R^{(i)} R^{(j)\top}$ is left out, as in the experiments of the paper ("the attitude information $R$ and $\omega$ are not dominant for $f_a$").

*Step 2: name the two robots.* Robot $i$ is the lower, simulated vehicle with $p^{(i)} = p$, $v^{(i)} = v$. Robot $j$ is the upper vehicle with $p^{(j)} = p_{top}$, $v^{(j)} = v_{top}$:

$$x^{(ij)} = [ p_{top} - p;\ v_{top} - v ]$$

*Step 3: name the two parts.*

$$\Delta p = p_{top} - p, \qquad \Delta v = v_{top} - v$$

*Result.* This is Eq. (1) of the main file.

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

**From the paper to Eq. (2)**

*Paper equations.* [Shi et al. 2022], page 6, Eq. 9, the general form for robot $i$ with $K$ types of neighbours:

$$\begin{bmatrix} f_a^{\mathcal{I}(i)}\big(r^{(i)}_{type_1}, \cdots, r^{(i)}_{type_K}\big) \cr \tau_a^{\mathcal{I}(i)}\big(r^{(i)}_{type_1}, \cdots, r^{(i)}_{type_K}\big) \end{bmatrix} \approx \rho_{\mathcal{I}(i)}\left(\sum_{k=1}^{K}\ \sum_{x^{(ij)} \in r^{(i)}_{type_k}} \phi_{\mathcal{I}(j)}\big(x^{(ij)}\big)\right) := \begin{bmatrix} \hat f_a^{(i)} \cr \hat\tau_a^{(i)} \end{bmatrix}$$

[Shi et al. 2022], page 6, Example 3, the same form for one large robot (3) next to two small robots (1, 2) and the environment (4):

$$\begin{bmatrix} f_a^{(3)} \cr \tau_a^{(3)} \end{bmatrix} = \begin{bmatrix} f_a^{large}\big(r^{(3)}_{small}, r^{(3)}_{large}, r^{(3)}_{env}\big) \cr \tau_a^{large}\big(r^{(3)}_{small}, r^{(3)}_{large}, r^{(3)}_{env}\big) \end{bmatrix} \approx \rho_{large}\Big(\phi_{small}(x^{(31)}) + \phi_{small}(x^{(32)}) + \phi_{env}(x^{(34)})\Big)$$

[Shi et al. 2022], page 11, Section VII-B, statements on the experiments: the torque is not learned ("we only learn $f_a$"), and of the force only the vertical component ("we only learn the z-component of $f_a$"). For a neighbour of the type "environment" the paper sets $p^{(j)} = 0$ and $v^{(j)} = 0$.

*Step 1: Eq. 9 for our case.* Two types of neighbours ($K = 2$): one upper vehicle and the environment. The double sum has two terms, as in Example 3 with one small robot:

$$\begin{bmatrix} \hat f_a \cr \hat\tau_a \end{bmatrix} = \rho\Big(\phi_{env}(x^{env}) + \phi_{small}(x^{top})\Big)$$

*Step 2: vertical force only.* As in the experiments of the paper, the network has one output, the vertical component of the force:

$$\hat f_{a,z} = \rho\Big(\phi_{env}(x^{env}) + \phi_{small}(x^{top})\Big)$$

*Step 3: insert the inputs.* For the upper vehicle, $x^{top} = (\Delta p, \Delta v)$ from Eq. (1). For the environment, $p^{(j)} = 0$ and $v^{(j)} = 0$ give the relative state $(-p, -v)$; our network uses only the height of the position, $(-p_z, -v)$. With our names $\phi_S = \phi_{small}$ and $\phi_G = \phi_{env}$:

$$\hat f_{a,z} = \rho\big(\phi_G(-p_z, -v) + \phi_S(\Delta p, \Delta v)\big)$$

*Step 4: units.* Our network is trained with the force in grams. A force of $n$ grams is $n \cdot g / 1000$ newtons:

$$F = \frac{g}{1000}\ \rho\big(\phi_G(-p_z, -v) + \phi_S(\Delta p, \Delta v)\big)$$

*Step 5: gate (ours).* The term of the upper vehicle is multiplied by $\gamma$ of Eq. (3), which is 1 when the upper vehicle is close above and 0 otherwise:

$$F = \frac{g}{1000}\ \rho\big(\phi_G(-p_z, -v) + \gamma \phi_S(\Delta p, \Delta v)\big)$$

*Step 6: scale (ours).* The result is multiplied by the fitted scale $s_{dw}$ of Eq. (7):

$$F_{dw} = s_{dw} \frac{g}{1000}\ \rho\big(\phi_G(-p_z, -v) + \gamma \phi_S(\Delta p, \Delta v)\big)$$

*Result.* This is Eq. (2) of the main file. Steps 1 to 3 follow the paper; steps 4 to 6 are ours.

| paper | ours |
|---|---|
| $\rho_{\mathcal{I}(i)}$ | $\rho$ |
| $\phi_{\mathcal{I}(j)}$ for a neighbouring vehicle ($\phi_{small}$ in Example 3) | $\phi_S$ |
| $\phi_{\mathcal{I}(j)}$ for the environment ($\phi_{env}$ in Example 3) | $\phi_G$ |
| $x^{(ij)}$ for the upper vehicle | $(\Delta p, \Delta v)$ |
| $x^{(ij)}$ for the environment | $(-p_z, -v)$ |
| $\hat f_a^{(i)}$: force, three components | $F_{dw}$: vertical component only |
| $\hat\tau_a^{(i)}$: torque | not used |
| – | $s_{dw}$, $g / 1000$ and $\gamma$ are ours |

### (c) Lift loss of a rotor in the jet of the upper vehicle

Equation: [Eq. (4) of the main file](SUMMARY_SIM_FIT_DOWNWASH_2026-12-14.md#c-lift-loss-of-a-rotor-in-the-jet-of-the-upper-vehicle)

**Symbols**

- $\delta F_j$: lift loss of rotor $j = 1 \ldots 4$ of the lower vehicle (N, negative = lost), the input of Eq. (5)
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

**From the paper to Eq. (4)**

*Paper equations.* [Jain et al. 2019], page 2, Section II-A, Eq. 1, the air speed on the axis of the jet at the distance $z$ below the upper vehicle:

$$V_{max}(z) = \sqrt{\frac{T}{2\rho A_p}}\ \frac{c_{ax} L}{(z - z_0)}$$

[Jain et al. 2019], page 2, Section II-A, Eq. 2, the air speed at the horizontal distance $r$ from the axis:

$$V(z, r) = V_{max}(z) \exp\left(-c_{rad}\left(\frac{r}{z - z_0}\right)^{2}\right)$$

[Jain et al. 2019], page 3, Section II-C, Eq. 6, the change of the thrust of propeller $i$ in an oncoming air speed $v_{on}$:

$$\Delta f_{pi}(\omega_{pi}, v_{on}) = -b_v v_{on} \omega_{pi}^{2}$$

[Jain et al. 2019], page 3, Eq. 7, says which air speed a propeller sees: $v_{on}(z_i, r_i)$, the air speed of the jet at the position $(z_i, r_i)$ of propeller $i$.

*Step 1: insert Eq. 1 into Eq. 2.*

$$V(z, r) = \sqrt{\frac{T}{2\rho A_p}}\ \frac{c_{ax} L}{z - z_0}\ \exp\left(-c_{rad}\frac{r^{2}}{(z - z_0)^{2}}\right)$$

*Step 2: insert this air speed into Eq. 6.* The oncoming air speed of a propeller at $(z, r)$ is $v_{on} = V(z, r)$:

$$\Delta f_{pi} = -b_v \omega_{pi}^{2} \sqrt{\frac{T}{2\rho A_p}}\ \frac{c_{ax} L}{z - z_0}\ \exp\left(-c_{rad}\frac{r^{2}}{(z - z_0)^{2}}\right)$$

*Step 3: write the exponent with a width.* Define $\sigma(z) = (z - z_0) / \sqrt{2 c_{rad}}$. Then $2\sigma(z)^2 = (z - z_0)^2 / c_{rad}$, so

$$c_{rad}\frac{r^{2}}{(z - z_0)^{2}} = \frac{r^{2}}{2\sigma(z)^{2}}$$

and the exponential is a Gaussian of width $\sigma(z)$:

$$\Delta f_{pi} = -b_v \omega_{pi}^{2} \sqrt{\frac{T}{2\rho A_p}}\ c_{ax} L\ \frac{1}{z - z_0}\ \exp\left(-\frac{r^{2}}{2\sigma(z)^{2}}\right)$$

*Step 4: rename.* Propeller index $i \to j$, air density $\rho \to \rho_{air}$ (in our files $\rho$ is a part of the network):

$$\Delta f_{p_j} = -b_v \omega_{p_j}^{2} \sqrt{\frac{T}{2\rho_{air} A_p}}\ c_{ax} L\ \frac{1}{z - z_0}\ \exp\left(-\frac{r^{2}}{2\sigma(z)^{2}}\right)$$

*Step 5: scale (ours).* The lift loss of rotor $j$ is this change of thrust times the fitted scale $s_{pl}$ of Eq. (7):

$$\delta F_j = s_{pl} \Delta f_{p_j}$$

*Result.* Steps 4 and 5 together are Eq. (4) of the main file. Steps 1 to 3 only combine and rewrite the paper equations; step 4 renames; step 5 is ours.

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

**From the paper to Eq. (5)**

*Paper equation.* [Jain et al. 2019], page 3, Section II-C, Eq. 8, the torque from the changes of thrust of the $n$ propellers; $r_i$ is the position vector of propeller $i$, $r$ that of the centre of mass, $z_B$ the unit vector along the body $z$ axis:

$$T_P = \sum_{i=1}^{n} (r_i - r) \times (z_B) \Delta f_{pi}$$

*Step 1: four rotors, body frame.* $n = 4$, index $j$. In the body frame the lever arm of rotor $j$ is $r_j - r = (x_j, y_j, z_j)^{\top}$ and $z_B = (0, 0, 1)^{\top}$:

$$T_P = \sum_{j=1}^{4} \begin{pmatrix} x_j \cr y_j \cr z_j \end{pmatrix} \times \begin{pmatrix} 0 \cr 0 \cr 1 \end{pmatrix} \Delta f_{p_j}$$

*Step 2: work out the cross product.* With $a \times b = (a_2 b_3 - a_3 b_2,\ a_3 b_1 - a_1 b_3,\ a_1 b_2 - a_2 b_1)^{\top}$:

$$\begin{pmatrix} x_j \cr y_j \cr z_j \end{pmatrix} \times \begin{pmatrix} 0 \cr 0 \cr 1 \end{pmatrix} = \begin{pmatrix} y_j \cdot 1 - z_j \cdot 0 \cr z_j \cdot 0 - x_j \cdot 1 \cr x_j \cdot 0 - y_j \cdot 0 \end{pmatrix} = \begin{pmatrix} y_j \cr -x_j \cr 0 \end{pmatrix}$$

The height $z_j$ of the rotor drops out, so only $(x_j, y_j)$ is needed. The third component is zero: no yaw torque.

*Step 3: insert.*

$$T_P = \sum_{j=1}^{4} \big( y_j \Delta f_{p_j},\ -x_j \Delta f_{p_j},\ 0 \big)^{\top}$$

*Step 4: rename and use the scaled lift loss.* $T_P \to \tau_{pl}$, and $\Delta f_{p_j}$ is replaced by $\delta F_j = s_{pl} \Delta f_{p_j}$ of Eq. (4):

$$\tau_{pl} = \sum_{j=1}^{4} \big( y_j \delta F_j,\ -x_j \delta F_j,\ 0 \big)^{\top}$$

*Result.* This is Eq. (5) of the main file. It is Eq. 8 of the paper in components; the only addition is the factor $s_{pl}$ inside $\delta F_j$.

| paper | ours |
|---|---|
| $T_P$ | $\tau_{pl}$ |
| $r_i - r$: position of propeller $i$ relative to the centre of mass | $(x_j, y_j, z_j)$; $z_j$ drops out |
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

**From the paper to Eq. (6)**

No paper equation: Eq. (6) is Newton's and Euler's equation of a rigid body.

*Step 1: without downwash.* Gravity, motor thrust along the body $z$ axis, air drag; motor torque and the gyroscopic term:

$$m a = -m g e_z + z_b \sum_{i=1}^{4} F_i + F_{drag}, \qquad J \dot\omega = \tau_{mot} - \omega \times J\omega$$

*Step 2: add the downwash as external force and torque.* The vertical force $F_{dw}$ of Eq. (2) acts along the world axis $e_z$; the torque $\tau_{pl}$ of Eq. (5) is given in the body frame, like $\tau_{mot}$:

$$m a = -m g e_z + z_b \sum_{i=1}^{4} F_i + F_{dw} e_z + F_{drag}, \qquad J \dot\omega = \tau_{mot} + \tau_{pl} - \omega \times J\omega$$

*Result.* This is Eq. (6) of the main file.

### (f) Fitted numbers

Equation: [Eq. (7) of the main file](SUMMARY_SIM_FIT_DOWNWASH_2026-12-14.md#f-fitted-numbers)

**Symbols**

- $\psi = (\psi_1, \psi_2)$: the two numbers the fit changes
- $s_{dw}$: scale of the force, Eq. (2)
- $s_{pl}$: plume scale, Eq. (4)

**Details**

- The two scales are correction factors, not physical constants.

**From the paper to Eq. (7)**

No paper equation: Eq. (7) is ours.

*Step 1: what is needed.* Two positive factors $s_{dw}$ and $s_{pl}$ that an optimiser without limits can change.

*Step 2: form.* Each scale is its start value times an exponential. For every real $\psi_1$, $\psi_2$ the exponential is positive, so the scales stay positive; $\psi = 0$ gives the start values:

$$s_{dw} = 1.185 e^{\psi_1}, \qquad s_{pl} = 1.4 e^{\psi_2}$$

*Result.* This is Eq. (7) of the main file.

### (g) Cost

Equation: [Eq. (8) of the main file](SUMMARY_SIM_FIT_DOWNWASH_2026-12-14.md#g-cost)

**Symbols**

- $p, v, q, \omega$: simulated position, velocity, attitude quaternion and body rates
- superscript $log$: the same from the real flight
- $t$: time from the start of the scenario
- $T_s$: its duration
- $\lVert\cdot\rVert$: Euclidean norm
- $\psi$ from Eq. (7)

**From the paper to Eq. (8)**

*Paper equation.* [Krishna et al. 2025], page 2, Section III, Eq. 3, the system-identification cost over a trajectory of $T$ steps; $x_t$ is the state of the model, $x_t^{sys}$ the state of the real system:

$$J^{sysId}\big(\theta, \beta, \lbrace x_t^{sys}\rbrace \big) := \frac{1}{T}\sum_{t=1}^{T} \lVert x_t - x_t^{sys} \rVert_2^2$$

*Step 1: write the state in its four parts.* With $x = (p, v, q, \omega)$ the squared norm of the difference is the sum of the squared norms of the parts:

$$\lVert x_t - x_t^{sys} \rVert_2^2 = \lVert p - p^{sys}\rVert^2 + \lVert v - v^{sys}\rVert^2 + \lVert q - q^{sys}\rVert^2 + \lVert \omega - \omega^{sys}\rVert^2$$

*Step 2: rename.* The real system is the logged flight: $sys \to log$. The average $\frac{1}{T}\sum_{t=1}^{T}$ is written as the mean over the time of the scenario, $0 \lt t \le T_s$. The cost depends on the fitted numbers only, $J^{sysId}(\theta, \beta, \cdot) \to J_{fit}(\psi)$, because the gains $\theta$ are fixed and $\psi$ takes the place of $\beta$:

$$J_{fit}(\psi) = \underset{0 \lt t \le T_s}{\mathrm{mean}}\Big[ \lVert p - p^{log}\rVert^2 + \lVert v - v^{log}\rVert^2 + \lVert q - q^{log}\rVert^2 + \lVert \omega - \omega^{log}\rVert^2 \Big]$$

*Step 3: several flights (ours).* The paper uses one flight. We use one flight in each of five scenarios and take the mean of their costs:

$$J_{fit}(\psi) = \underset{\text{scenarios}}{\mathrm{mean}}\ \ \underset{0 \lt t \le T_s}{\mathrm{mean}}\Big[ \lVert p - p^{log}\rVert^2 + \lVert v - v^{log}\rVert^2 + \lVert q - q^{log}\rVert^2 + \lVert \omega - \omega^{log}\rVert^2 \Big]$$

*Result.* This is Eq. (8) of the main file. Steps 1 and 2 rewrite the paper equation; step 3 is ours.

| paper | ours |
|---|---|
| $J^{sysId}$ | $J_{fit}$ |
| $\beta$ (model parameters) | $\psi$ |
| $x_t$ (state of the model) | $p, v, q, \omega$, written out |
| $x_t^{sys}$ (state of the real system) | $p^{log}, v^{log}, q^{log}, \omega^{log}$ |
| $\frac{1}{T}\sum_{t=1}^{T}$ | mean over $0 \lt t \le T_s$ |
| – | the mean over the scenarios is ours |

---

## 4. Where each quantity comes from in the implementation

For every equation of the main file: where the implementation takes each part from.

### Eq. (1), relative state

| part | where it comes from |
|---|---|
| $p$, $v$ of the lower vehicle | the simulated state at this step (not the log) |
| $p$, $v$ of the upper vehicle | scenarios A1 and A8: its logged flight path; other scenarios: its planned path |

### Eq. (2), force

| part | where it comes from |
|---|---|
| $\phi_G$, $\phi_S$, $\rho$ | three small networks; weights in `simulator/frsim/data/ns2_v2.npz`, trained once on 73 of our flights, then fixed |
| inputs | Eq. (1) for $\phi_S$; own height and velocity with a minus sign for $\phi_G$ |
| $g/1000$ | unit conversion, grams to newtons |
| $s_{dw}$ | Eq. (7), the fitted scale |

### Eq. (3), gate

| part | where it comes from |
|---|---|
| 0.2 m, 1.5 m/s | fixed constants, taken from `neuralswarm.py` of the Crazyswarm2 simulator |
| "above" | computed from the two positions at this step |

### Eq. (4), lift loss

The implementation does not use the single symbols of Eq. (4) ($b_v$, $\omega_{p_j}$, $T$, $\rho_{air}$, $A_p$, $c_{ax}$, $L$, $z_0$, $c_{rad}$). It uses three numbers that were fitted once on our own flights; the effect of these symbols is inside the three numbers.

| part | where it comes from |
|---|---|
| strength | 0.0537 N: lift that one rotor loses in the middle of the jet, 0.4 m below the upper vehicle |
| decay with the height | exponent 0.60 |
| width of the jet | 0.0626 m, constant (the fitted 0.0608 m times 1.0293 from a calibration of 30 October 2026) |
| origin of the three numbers | one fit on 6214 windows of 0.5 s from 233 two-vehicle flights (`experiments/fbl/sysid/fit_plume_torque.py`); stored in `simulator/frsim/data/calibration.json` |
| $z$, $r$ of each rotor | computed at every step from the simulated position and attitude, the rotor positions and the position of the upper vehicle |
| $s_{pl}$ | Eq. (7), the fitted scale |

### Eq. (5), torque

| part | where it comes from |
|---|---|
| $x_j$, $y_j$ | fixed geometry: ±0.0354 m in the body frame (arm 0.050 m × 0.7071) |
| $\delta F_j$ | Eq. (4) |

### Eq. (6), motion

| part | where it comes from |
|---|---|
| mass, inertia | fixed simulator constants: 0.0411 kg; the inertia of the controller × 1.8 (yaw: additionally × 0.556) |
| motor forces $F_i$ | simulated controller and motor model with the flown gains |
| $F_{dw}$, $\tau_{pl}$ | Eqs. (2) and (5), recomputed every 2 ms |

### Eq. (7), fitted numbers

| part | where it comes from |
|---|---|
| $\psi$ | the only values the fit changes; they start from the values of the previous round |
| 1.4 | grid search on earlier flights (A1, A8, A4) so that the simulated tracking error matches the real one |
| 1.185 | 1.5 from the same search × 0.79, the measured ratio of real to simulated downwash force |

### Eq. (8), cost

| part | where it comes from |
|---|---|
| $p$, $v$, $q$, $\omega$ | the simulated flight |
| $p^{log}$, $v^{log}$, $q^{log}$, $\omega^{log}$ | the logged real flight of this round, on a 10 ms grid |
| scenarios | the usable flights of the round (five when all are good) |
