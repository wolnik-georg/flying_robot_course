"""Symbolic check of the derivation steps in SUMMARY_SIM_FIT_DOWNWASH_EXTENSION_2026-12-14.md.

Tool: SymPy (open-source computer algebra). Run:  python3 check_summary_derivations.py
Each check builds the paper equations as printed, performs the step, and tests that the
difference to the equation of the main file simplifies to exactly zero.
What this proves: the algebra between the paper equations and our equations.
What it does not prove: that the paper equations were copied correctly (manual check),
and that our additions (s_dw, s_pl, gate, mean over scenarios) are good modelling choices.
"""
import sympy as sp

ok = True
def check(name, expr):
    global ok
    z = sp.simplify(expr)
    good = (z == 0) if not isinstance(z, sp.MatrixBase) else (z == sp.zeros(*z.shape))
    ok &= bool(good)
    print(("PASS  " if good else "FAIL  ") + name)

# ---------- Eq. (4): Jain Eqs. 1, 2, 6 -> main-file form ----------
T, rho, A_p, c_ax, L, z, z0, r, c_rad, b_v, w, s_pl = sp.symbols(
    'T rho A_p c_ax L z z_0 r c_rad b_v omega s_pl', positive=True)
V_max = sp.sqrt(T / (2 * rho * A_p)) * c_ax * L / (z - z0)              # Jain Eq. 1
V = V_max * sp.exp(-c_rad * (r / (z - z0))**2)                           # Jain Eq. 2
df_paper = -b_v * V * w**2                                               # Jain Eq. 6 with v_on = V(z, r)
step1 = sp.sqrt(T / (2 * rho * A_p)) * c_ax * L / (z - z0) * sp.exp(-c_rad * r**2 / (z - z0)**2)
check("Eq. (4) step 1: Eq. 1 inserted into Eq. 2", V - step1)
step2 = -b_v * w**2 * step1
check("Eq. (4) step 2: air speed inserted into Eq. 6", df_paper - step2)
sigma = (z - z0) / sp.sqrt(2 * c_rad)
check("Eq. (4) step 3: c_rad r^2/(z-z0)^2 = r^2/(2 sigma^2)", c_rad * r**2 / (z - z0)**2 - r**2 / (2 * sigma**2))
df_main = -b_v * w**2 * sp.sqrt(T / (2 * rho * A_p)) * c_ax * L * (1 / (z - z0)) * sp.exp(-r**2 / (2 * sigma**2))
check("Eq. (4) steps 3-4: main-file form equals the combined paper equations", df_paper - df_main)
check("Eq. (4) step 5: with s_pl = 1 the lift loss is the paper model", (s_pl * df_main).subs(s_pl, 1) - df_paper)

# ---------- Eq. (5): Jain Eq. 8 -> components ----------
x1, x2, x3, x4, y1, y2, y3, y4, h1, h2, h3, h4 = sp.symbols('x1:5 y1:5 h1:5', real=True)
d1, d2, d3, d4 = sp.symbols('dF1:5', real=True)
zB = sp.Matrix([0, 0, 1])
T_P = sp.zeros(3, 1)
for xj, yj, hj, dj in zip((x1, x2, x3, x4), (y1, y2, y3, y4), (h1, h2, h3, h4), (d1, d2, d3, d4)):
    T_P += sp.Matrix([xj, yj, hj]).cross(zB) * dj                        # Jain Eq. 8, body frame, n = 4
tau_main = sp.zeros(3, 1)
for xj, yj, dj in zip((x1, x2, x3, x4), (y1, y2, y3, y4), (d1, d2, d3, d4)):
    tau_main += sp.Matrix([yj * dj, -xj * dj, 0])                        # main file Eq. (5)
check("Eq. (5): cross product in components equals Jain Eq. 8 (rotor height drops out, yaw = 0)", T_P - tau_main)

# ---------- Eq. (8): Krishna Eq. 3 -> four parts ----------
p = sp.Matrix(sp.symbols('p1:4', real=True)); pl = sp.Matrix(sp.symbols('pl1:4', real=True))
v = sp.Matrix(sp.symbols('v1:4', real=True)); vl = sp.Matrix(sp.symbols('vl1:4', real=True))
q = sp.Matrix(sp.symbols('q1:5', real=True)); ql = sp.Matrix(sp.symbols('ql1:5', real=True))
om = sp.Matrix(sp.symbols('w1:4', real=True)); oml = sp.Matrix(sp.symbols('wl1:4', real=True))
x = sp.Matrix.vstack(p, v, q, om); xl = sp.Matrix.vstack(pl, vl, ql, oml)
whole = (x - xl).dot(x - xl)                                             # || x - x_sys ||^2
parts = (p - pl).dot(p - pl) + (v - vl).dot(v - vl) + (q - ql).dot(q - ql) + (om - oml).dot(om - oml)
check("Eq. (8) step 1: squared norm of the state = sum of the four parts", whole - parts)

# ---------- Eq. (2): units, and Eq. (7): positivity ----------
n, g = sp.symbols('n g', positive=True)
check("Eq. (2) step 4: n grams = n g / 1000 newtons", (n / 1000) * g - n * g / 1000)
psi = sp.symbols('psi', real=True)
pos = sp.ask(sp.Q.positive(sp.Rational(1185, 1000) * sp.exp(psi)), sp.Q.real(psi))
ok &= bool(pos)
print(("PASS  " if pos else "FAIL  ") + "Eq. (7): start value times exp(psi) is positive for every real psi")
check("Eq. (7): psi = 0 gives the start value", (sp.Rational(1185, 1000) * sp.exp(psi)).subs(psi, 0) - sp.Rational(1185, 1000))

print("\nALL CHECKS PASSED" if ok else "\nSOME CHECK FAILED")
raise SystemExit(0 if ok else 1)
