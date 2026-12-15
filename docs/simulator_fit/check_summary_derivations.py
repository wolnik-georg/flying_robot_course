"""Symbolic check of the derivation steps in SUMMARY_SIM_FIT_DOWNWASH_EXTENSION_2026-12-14.md.

Tool: SymPy (open-source computer algebra). Run:  python3 check_summary_derivations.py

Every equation of the summary, (1) to (9), has at least one check. Each check builds the
paper equation as printed (or the earlier step), performs the step, and tests that the
difference to our equation simplifies to exactly zero.

What this proves: the algebra, the renaming and the special cases between the paper
equations and our equations.
What it does not prove: that the paper equations were copied correctly (compared by hand
with the PDF pages), and that our additions (s_dw, s_pl, gate, mean over scenarios) are
good modelling choices.
"""

import sympy as sp

ok = True
count = 0


def check(name, expr):
    """PASS if expr (scalar or matrix) simplifies to exactly zero."""
    global ok, count
    count += 1
    z = sp.simplify(expr)
    good = (z == sp.zeros(*z.shape)) if isinstance(z, sp.MatrixBase) else (z == 0)
    ok &= bool(good)
    print(("PASS  " if good else "FAIL  ") + name)


def check_true(name, cond):
    """PASS if cond is exactly True."""
    global ok, count
    count += 1
    good = cond is True or cond == sp.true
    ok &= bool(good)
    print(("PASS  " if good else "FAIL  ") + name)


# ====================== Eq. (1): relative state ======================
# Shi et al. 2022, p. 11: x_ij = [p_j - p_i ; v_j - v_i]  (experiments, no attitude term)
p = sp.Matrix(sp.symbols("p_x p_y p_z", real=True))
v = sp.Matrix(sp.symbols("v_x v_y v_z", real=True))
p_top = sp.Matrix(sp.symbols("ptop_x ptop_y ptop_z", real=True))
v_top = sp.Matrix(sp.symbols("vtop_x vtop_y vtop_z", real=True))
p_i, v_i, p_j, v_j = p, v, p_top, v_top  # step 2: robot i = lower vehicle, robot j = upper vehicle
x_ij = sp.Matrix.vstack(p_j - p_i, v_j - v_i)  # paper, experiments
dp = p_top - p  # main file Eq. (1)
dv = v_top - v
check("Eq. (1): paper relative state with i = lower, j = upper equals (dp, dv)", x_ij - sp.Matrix.vstack(dp, dv))

# ====================== Eq. (2): force ======================
rho_net, phi_small, phi_env = sp.Function("rho"), sp.Function("phi_small"), sp.Function("phi_env")
phi_S, phi_G = phi_small, phi_env  # step 3: our names
X_top, X_env = sp.symbols("X_top X_env")  # stand for the vector inputs
# Shi Eq. 9: rho( sum over the K types, sum over the neighbours of each type, phi_type(x) )
neighbours = {phi_env: [X_env], phi_small: [X_top]}  # our case: K = 2, one neighbour of each type
eq9 = rho_net(sum(phi(x) for phi, xs in neighbours.items() for x in xs))
step1 = rho_net(phi_env(X_env) + phi_small(X_top))
check("Eq. (2) step 1: Shi Eq. 9 with K = 2 and one neighbour per type has two terms", eq9 - step1)
# Shi Example 3 with one small robot instead of two is the same form
example3 = rho_net(sum(phi_small(x) for x in [X_top]) + phi_env(X_env))
check("Eq. (2) step 1: same as Shi Example 3 with one small robot", example3 - step1)
# step 3: environment input. Paper: p_j = 0, v_j = 0, so the relative state is (-p, -v)
x_env_paper = sp.Matrix.vstack(sp.zeros(3, 1) - p, sp.zeros(3, 1) - v)
check("Eq. (2) step 3: environment with p_j = 0, v_j = 0 gives (-p, -v)", x_env_paper - sp.Matrix.vstack(-p, -v))
ours_env = sp.Matrix([-p[2], -v[0], -v[1], -v[2]])  # ours: height and velocity only
check("Eq. (2) step 3: our input (-p_z, -v) is the paper input without p_x, p_y", x_env_paper.extract([2, 3, 4, 5], [0]) - ours_env)
# steps 4-6 with scalar stand-ins for the two network terms
a_G, a_S = sp.symbols("a_G a_S", real=True)  # phi_G(...), phi_S(...)
g, s_dw, gamma, n_gram = sp.symbols("g s_dw gamma n", positive=True)
check("Eq. (2) step 4: n grams = n g / 1000 newtons", (n_gram / 1000) * g - n_gram * g / 1000)
step3 = rho_net(a_G + a_S)
step4 = g / 1000 * step3
step5 = g / 1000 * rho_net(a_G + gamma * a_S)
step6 = s_dw * g / 1000 * rho_net(a_G + gamma * a_S)  # main file Eq. (2)
check("Eq. (2) step 5: with gate = 1 the gated form is step 4", step5.subs(gamma, 1) - step4)
check("Eq. (2) step 5: with gate = 0 only the floor term is left", step5.subs(gamma, 0) - g / 1000 * rho_net(a_G))
check("Eq. (2) step 6: with s_dw = 1 the scaled form is step 5", step6.subs(s_dw, 1) - step5)
check("Eq. (2): with s_dw = 1 and gate = 1 the main-file form is the paper form in newtons", step6.subs({s_dw: 1, gamma: 1}) - step4)

# ====================== Eq. (3): gate ======================
dpx, dpy, dpz, dvx = sp.symbols("dp_x dp_y dp_z dv_x", real=True)
gate = sp.Piecewise((1, (dpz > 0) & (sp.Abs(dpx) < sp.Rational(2, 10)) & (sp.Abs(dpy) < sp.Rational(2, 10)) & (sp.Abs(dvx) < sp.Rational(15, 10))), (0, True))
inside = {dpz: sp.Rational(4, 10), dpx: sp.Rational(1, 10), dpy: -sp.Rational(1, 10), dvx: 1}
check("Eq. (3): gate = 1 when all four conditions hold", gate.subs(inside) - 1)
for name, change in [
    ("upper vehicle not above (dp_z <= 0)", {dpz: 0}),
    ("|dp_x| at the limit 0.2 m", {dpx: sp.Rational(2, 10)}),
    ("|dp_y| at the limit 0.2 m", {dpy: -sp.Rational(2, 10)}),
    ("|dv_x| at the limit 1.5 m/s", {dvx: sp.Rational(15, 10)}),
]:
    check("Eq. (3): gate = 0 when " + name, gate.subs({**inside, **change}))

# ====================== Eq. (4): lift loss ======================
T, rho, A_p, c_ax, L, z, z0, r, c_rad, b_v, w, s_pl = sp.symbols("T rho A_p c_ax L z z_0 r c_rad b_v omega s_pl", positive=True)
V_max = sp.sqrt(T / (2 * rho * A_p)) * c_ax * L / (z - z0)  # Jain Eq. 1
V = V_max * sp.exp(-c_rad * (r / (z - z0)) ** 2)  # Jain Eq. 2
df_paper = -b_v * V * w**2  # Jain Eq. 6 with v_on = V(z, r)
step1 = sp.sqrt(T / (2 * rho * A_p)) * c_ax * L / (z - z0) * sp.exp(-c_rad * r**2 / (z - z0) ** 2)
check("Eq. (4) step 1: Jain Eq. 1 inserted into Eq. 2", V - step1)
step2 = -b_v * w**2 * step1
check("Eq. (4) step 2: air speed inserted into Jain Eq. 6", df_paper - step2)
sigma = (z - z0) / sp.sqrt(2 * c_rad)
check("Eq. (4) step 3: 2 sigma^2 = (z - z0)^2 / c_rad", 2 * sigma**2 - (z - z0) ** 2 / c_rad)
check("Eq. (4) step 3: c_rad r^2/(z-z0)^2 = r^2/(2 sigma^2)", c_rad * r**2 / (z - z0) ** 2 - r**2 / (2 * sigma**2))
rho_air = rho  # step 4: renaming only
df_main = -b_v * w**2 * sp.sqrt(T / (2 * rho_air * A_p)) * c_ax * L * (1 / (z - z0)) * sp.exp(-(r**2) / (2 * sigma**2))
check("Eq. (4) steps 3-4: main-file form equals the combined paper equations", df_paper - df_main)
dF = s_pl * df_main  # step 5, main file Eq. (4)
check("Eq. (4) step 5: with s_pl = 1 the lift loss is the paper model", dF.subs(s_pl, 1) - df_paper)

# ====================== Eq. (5): torque ======================
x1, x2, x3, x4, y1, y2, y3, y4, h1, h2, h3, h4 = sp.symbols("x1:5 y1:5 h1:5", real=True)
d1, d2, d3, d4 = sp.symbols("dF1:5", real=True)
xs, ys, hs, ds = (x1, x2, x3, x4), (y1, y2, y3, y4), (h1, h2, h3, h4), (d1, d2, d3, d4)
zB = sp.Matrix([0, 0, 1])
check("Eq. (5) step 2: (x, y, z) x (0, 0, 1) = (y, -x, 0)", sp.Matrix([x1, y1, h1]).cross(zB) - sp.Matrix([y1, -x1, 0]))
T_P = sp.zeros(3, 1)
for xj, yj, hj, dj in zip(xs, ys, hs, ds):
    T_P += sp.Matrix([xj, yj, hj]).cross(zB) * dj  # Jain Eq. 8, body frame, n = 4
tau_main = sp.zeros(3, 1)
for xj, yj, dj in zip(xs, ys, ds):
    tau_main += sp.Matrix([yj * dj, -xj * dj, 0])  # main file Eq. (5)
check("Eq. (5): component form equals Jain Eq. 8 for four rotors", T_P - tau_main)
check("Eq. (5): the rotor heights drop out", sp.Matrix([T_P.diff(h) for h in hs]))
check("Eq. (5): the yaw component is zero", T_P[2])

# ====================== Eq. (6): motion ======================
m = sp.symbols("m", positive=True)
F_sum, F_dw = sp.symbols("F_sum F_dw", real=True)  # sum of the four motor thrusts, downwash force
e_z = sp.Matrix([0, 0, 1])
z_b = sp.Matrix(sp.symbols("zb_x zb_y zb_z", real=True))
F_drag = sp.Matrix(sp.symbols("Fd_x Fd_y Fd_z", real=True))
om = sp.Matrix(sp.symbols("om_x om_y om_z", real=True))
tau_mot = sp.Matrix(sp.symbols("tm_x tm_y tm_z", real=True))
tau_pl = sp.Matrix(sp.symbols("tp_x tp_y tp_z", real=True))
J = sp.diag(*sp.symbols("J_x J_y J_z", positive=True))
force_1 = -m * g * e_z + z_b * F_sum + F_drag  # step 1, without downwash
torque_1 = tau_mot - om.cross(J * om)
force_2 = -m * g * e_z + z_b * F_sum + F_dw * e_z + F_drag  # main file Eq. (6)
torque_2 = tau_mot + tau_pl - om.cross(J * om)
check("Eq. (6): the force equation differs from the one without downwash by F_dw e_z only", force_2 - force_1 - F_dw * e_z)
check("Eq. (6): the torque equation differs from the one without downwash by tau_pl only", torque_2 - torque_1 - tau_pl)
check("Eq. (6): F_dw acts on the vertical axis only", (force_2 - force_1)[:2, :])
check("Eq. (6): without downwash (F_dw = 0, tau_pl = 0) the standard equations are left", sp.Matrix.vstack(force_2.subs(F_dw, 0) - force_1, torque_2.subs(dict(zip(tau_pl, [0, 0, 0]))) - torque_1))

# ====================== Eq. (7): scales ======================
psi1, psi2 = sp.symbols("psi_1 psi_2", real=True)
s_dw_expr = sp.Rational(1185, 1000) * sp.exp(psi1)
s_pl_expr = sp.Rational(14, 10) * sp.exp(psi2)
check_true("Eq. (7): s_dw is positive for every real psi_1", sp.ask(sp.Q.positive(s_dw_expr), sp.Q.real(psi1)))
check_true("Eq. (7): s_pl is positive for every real psi_2", sp.ask(sp.Q.positive(s_pl_expr), sp.Q.real(psi2)))
check("Eq. (7): psi_1 = 0 gives the start value 1.185", s_dw_expr.subs(psi1, 0) - sp.Rational(1185, 1000))
check("Eq. (7): psi_2 = 0 gives the start value 1.4", s_pl_expr.subs(psi2, 0) - sp.Rational(14, 10))

# ====================== Eq. (8): cost ======================
P = sp.Matrix(sp.symbols("P1:4", real=True))
Pl = sp.Matrix(sp.symbols("Pl1:4", real=True))
Vv = sp.Matrix(sp.symbols("V1:4", real=True))
Vl = sp.Matrix(sp.symbols("Vl1:4", real=True))
Q = sp.Matrix(sp.symbols("Q1:5", real=True))
Ql = sp.Matrix(sp.symbols("Ql1:5", real=True))
W = sp.Matrix(sp.symbols("W1:4", real=True))
Wl = sp.Matrix(sp.symbols("Wl1:4", real=True))
X = sp.Matrix.vstack(P, Vv, Q, W)  # x = (p, v, q, omega)
Xl = sp.Matrix.vstack(Pl, Vl, Ql, Wl)  # x_sys, renamed "log"
whole = (X - Xl).dot(X - Xl)  # || x - x_sys ||_2^2, Krishna Eq. 3
parts = (P - Pl).dot(P - Pl) + (Vv - Vl).dot(Vv - Vl) + (Q - Ql).dot(Q - Ql) + (W - Wl).dot(W - Wl)
check("Eq. (8) step 1: squared norm of the state = sum of the four parts", whole - parts)
e1, e2, e3 = sp.symbols("e1:4", real=True)  # squared differences at three time steps
check("Eq. (8) step 2: (1/T) sum over t is the mean over the time steps (T = 3)", sp.Rational(1, 3) * (e1 + e2 + e3) - sp.Add(e1, e2, e3) / 3)
c1, c2, c3, c4, c5 = sp.symbols("c1:6", real=True)  # cost of each of the five scenarios
mean5 = (c1 + c2 + c3 + c4 + c5) / 5
check("Eq. (8) step 3: with equal costs in all scenarios the mean is the cost of one flight (paper case)", mean5.subs({c2: c1, c3: c1, c4: c1, c5: c1}) - c1)
check("Eq. (8) step 3: the five scenarios have equal weight 1/5", sp.Matrix([mean5.diff(c) for c in (c1, c2, c3, c4, c5)]) - sp.Matrix([sp.Rational(1, 5)] * 5))

# ====================== Eq. (9): optimisation problem ======================
f, pi, Jfun = sp.Function("f"), sp.Function("pi"), sp.Function("J")
beta, psi, theta_l = sp.symbols("beta psi theta_l")
t, k = sp.symbols("t k", integer=True)
x = sp.IndexedBase("x")
u = sp.IndexedBase("u")
rename = {beta: psi, t: k}  # step 1
paper_dyn = x[t + 1] - f(x[t], u[t], beta)  # Krishna Eq. 8: x_{t+1} = f(x_t, u_t; beta)
paper_ctl = u[t] - pi(x[t], theta_l)  # u_t = pi(x_t; theta_l)
ours_dyn = x[k + 1] - f(x[k], u[k], psi)  # Eq. (9)
ours_ctl = u[k] - pi(x[k], theta_l)
check("Eq. (9): simulator constraint of Krishna Eq. 8 with beta -> psi, t -> k is ours", paper_dyn.subs(rename) - ours_dyn)
check("Eq. (9): controller constraint of Krishna Eq. 8 with t -> k is ours", paper_ctl.subs(rename) - ours_ctl)
check("Eq. (9): the cost J(beta) with beta -> psi is J(psi)", Jfun(beta).subs(rename) - Jfun(psi))

print(f"\n{count} checks.  " + ("ALL CHECKS PASSED" if ok else "SOME CHECK FAILED"))
raise SystemExit(0 if ok else 1)
