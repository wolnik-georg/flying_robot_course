"""DiffCoTune loop for S0 (Stage 3 dry run): "real drone" = frsim with noise on, tuning model = the differentiable S0 model.

One round (docs/diffcotune_spec.md section 2 / 3): fly theta_l once on each tuning scenario in frsim, fit beta (theta_l fixed, J_sysId
on the full state), tune theta (beta fixed, J_task on the 3-D position), the next round flies theta_{l+1}. Adam with the stop rule of the paper
on the cost normalised by its value at the start of the inner loop (decision 4, to be confirmed by this dry run); Adam state reset at the
start of every inner loop (OUR choice, the paper does not say). Everything runs in a pool of 4 spawned worker processes (one tuning scenario
per process; a worker also runs the frsim flights); the main process only does Adam and bookkeeping.
Parameters = log-factors: x = [phi (10 gains, relative to the S0 defaults), psi (4 beta, relative to the frozen calibration)].
"""
import json
import multiprocessing as mp
import os
import sys
import time
from pathlib import Path

import numpy as np

# Stage 3c: one torch-compile helper per process instead of 22 (memory); the setting is inherited by the spawned workers. Numbers are checked in C1.
os.environ.setdefault('TORCHINDUCTOR_COMPILE_THREADS', '1')
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))          # lab_fbl bundle: this folder first, so its reference / costs / usd_ingest win over the shared ones
import reference as R  # noqa: E402  (also puts simulator/ on sys.path)
from frsim import config, controllers  # noqa: E402
from frsim.scenarios import study_cells, tuning_cells  # noqa: E402
import crash_limit  # noqa: E402  USER DECISION 2026-12-03: crash tilt 70 deg for FBL as for S0-S3 (module docstring); frozen config.py untouched

# Stage 5: the controller of the run (S0 default = all earlier behaviour). Set DIFFCOTUNE_CONTROLLER=S2|S1|S3 in the environment BEFORE the import (spawned workers inherit it).
CTRL = os.environ.get('DIFFCOTUNE_CONTROLLER', 'S0')
MODEL_MODULES = {'S0': 's0_model', 'S2': 's2_model', 'S1': 's1_model', 'S3': 's3_model', 'FBL': 'fbl_model'}
# Stage F2 (FBL): NG = number of tuned gains (10 for S0-S3, 6 for FBL); the FBL variant (base | rom | both) is DIFFCOTUNE_FBL_VARIANT and is passed to frsim as FRSIM_FBL_VARIANT (set before any worker is spawned)
NG = 6 if CTRL == 'FBL' else 10
# Stage F2f (planning decision 18 Nov 2026): model crash guard, OFF by default (every earlier result is bit-identical). ON (FBL, cfwd only): in every Pool.rollouts step (tuning and beta fit) a cell whose MODEL rollout crashes
# (tilt >= FBL limit inside 0 < t <= scenario_s, any noise row) is dropped from that step's mean of J and gradient (equal weights over the rest); all cells crashed = ModelCrashAll (job stops, rc != 0). The strict rule for crashed
# REAL flights (run_loop, fit on usable flights only) is not changed.
MODEL_CRASH_GUARD = os.environ.get('DIFFCOTUNE_MODEL_CRASH_GUARD', '0') == '1'
if MODEL_CRASH_GUARD: assert CTRL == 'FBL' and os.environ.get('DIFFCOTUNE_GRAD_MODE') == 'cfwd', 'DIFFCOTUNE_MODEL_CRASH_GUARD needs controller FBL and grad mode cfwd'

# Stage F2g (planning/user decision 19 Nov 2026, rule B): DIFFCOTUNE_NOISEFREE_TASK_CELLS=A1 (comma list of scenario names, OFF = empty by default): in the tuning step (Pool.rollouts, kind task / task_fwd) these cells use the NOISE-FREE task cost
# (value and gradient) instead of the noisy one; every other cell, the beta fit (sysid), real flights, scoring and test evaluation are unchanged. Only for FBL (job jsons of the variant 'both').
RULE_B_CELLS = tuple(c for c in os.environ.get('DIFFCOTUNE_NOISEFREE_TASK_CELLS', '').split(',') if c)
if RULE_B_CELLS: assert CTRL == 'FBL', 'DIFFCOTUNE_NOISEFREE_TASK_CELLS is only for the FBL variants'


def rule_b_seeds(kind, scen, noise_seeds):
    """noise seeds of one cell's task rollout: None (noise-free) for a rule-B cell in a task kind, else unchanged."""
    return None if (RULE_B_CELLS and scen in RULE_B_CELLS and kind.split('_')[0] == 'task') else noise_seeds


# Stage F2h (planning decision 20 Nov 2026), OFF by default (every earlier result bit-identical): DIFFCOTUNE_FIT_RULE_A4=1 (FBL, needs the crash guard): at the start of each round's beta fit the model is run noise-free on every A4 cell of the fit set at the
# current beta and the round's gains; if one crashes (tilt >= FBL limit, 0 < t <= scenario_s) this round's fit excludes ALL A4 cells, else A4 stays in (with the F2f per-call guard). The tuning step is unchanged.
# Stage F2i (planning decision 21 Nov 2026): DIFFCOTUNE_FIT_RULE_A4=always = A4 is excluded from the beta fit in EVERY round (F2 setting), whatever the model does; '1' = the per-round rule above; '0' = off.
FIT_RULE_A4_MODE = os.environ.get('DIFFCOTUNE_FIT_RULE_A4', '0'); assert FIT_RULE_A4_MODE in ('0', '1', 'always'), FIT_RULE_A4_MODE
FIT_RULE_A4 = FIT_RULE_A4_MODE in ('1', 'always')
if FIT_RULE_A4: assert CTRL == 'FBL' and MODEL_CRASH_GUARD, 'DIFFCOTUNE_FIT_RULE_A4 needs controller FBL and the model crash guard'


class ModelCrashAll(RuntimeError):
    pass


def guard_summary(drop_log):
    """Per-step summary of Pool.drop_log entries (one entry per guarded rollouts call = one Adam epoch): per dropped cell the number of calls it was dropped in, the number of calls, the largest max tilt and the first onset."""
    out = {}
    for e in drop_log:
        for d in e['dropped']:
            k = '%s %s' % (d['scenario'], json.dumps(d['cell'], sort_keys=True, default=str)); o = out.setdefault(k, dict(scenario=d['scenario'], cell=d['cell'], calls_dropped=0, max_tilt=0.0, first_onset_s=None))
            o['calls_dropped'] += 1; o['max_tilt'] = max(o['max_tilt'], d['max_tilt']); o['first_onset_s'] = d['onset_s'] if o['first_onset_s'] is None else o['first_onset_s']
    return dict(calls=len(drop_log), dropped=list(out.values()))


def guard_mean(res, scen_list, kind, log=print):
    """res = [(J, g, info)] per cell of scen_list (info = fsens_fbl crash info). Returns (J, g, dropped) with the mean over the cells that did not crash (equal weights); raises ModelCrashAll if all crashed.
    dropped = [dict(scenario, cell, max_tilt, onset_s)]."""
    dropped = [dict(scenario=sc[0], cell=sc[1], max_tilt=r[2]['max_tilt'], onset_s=r[2]['onset_s']) for r, sc in zip(res, scen_list) if len(r) > 2 and r[2]['crash']]
    kept = [r for r in res if not (len(r) > 2 and r[2]['crash'])]
    if dropped: log('    model crash guard (%s): dropped %s' % (kind, '; '.join('%s %s max tilt %.1f deg onset %s s' % (d['scenario'], d['cell'], d['max_tilt'], 'n/a' if d['onset_s'] is None else '%.2f' % d['onset_s']) for d in dropped)))
    if not kept: raise ModelCrashAll('model crash guard (%s): all %d cells crashed in the model, no step possible' % (kind, len(res)))
    J = float(np.mean([r[0] for r in kept])); g = None if kept[0][1] is None else np.mean([r[1] for r in kept], axis=0)
    return J, g, dropped
if CTRL == 'FBL':
    os.environ['FRSIM_FBL_VARIANT'] = os.environ.get('DIFFCOTUNE_FBL_VARIANT', 'both')
    assert os.environ['FRSIM_FBL_VARIANT'] in ('base', 'rom', 'both'), 'FBL variants to tune: base, rom, both (net is never tuned, decision D3)'
# Stage 5b: how the gradient of the scalar cost is computed. 'reverse' (default, all earlier results) = torch.autograd backward, compiled block; 'forward' = forward mode (torch.func.jacfwd: one tangent per parameter,
# batched with vmap, eager block); both give the same autodiff gradient. Environment variable DIFFCOTUNE_GRAD_MODE, set BEFORE the import (spawned workers inherit it).
GRAD_MODE = os.environ.get('DIFFCOTUNE_GRAD_MODE', 'reverse')
# Stage 5c: 'mixed' = reverse everywhere except the noise-free beta fit on A1, whose gradient is the exact forward sensitivity computed in the compiled model (fsens.py); same gradient, other differentiation mode per scenario.
# Stage 7: 'mixed2' = 'mixed' plus the noisy task gradient (tuning step) on A1 by the same compiled forward sensitivity (reverse mode on A1 is rounding driven also with noise at the fitted beta of the rdfix runs); A8, CIRCLE, FIG8 stay on reverse.
# Stage 7 (user decision 15 Nov): 'cfwd' = the compiled forward sensitivity (fsens.py) for EVERY gradient, fit and tuning, on every scenario (S0-S3); reverse mode stays as 'task_R' / 'sysid_R' in the checks. Same autodiff gradient, other way of computing it.
assert GRAD_MODE in ('reverse', 'forward', 'mixed', 'mixed2', 'cfwd'), GRAD_MODE
# Stage 8 (user decisions 15 Nov): DIFFCOTUNE_METHOD = ours | paper (default ours: every earlier result stays reproducible). 'paper' = the method as close to Krishna et al. 2025 (arXiv 2505.24068) as the study allows:
# task cost = unweighted full-state ||x - x*||^2 (costs.TASK_FORM), J_sysId = unweighted p + v + q + w, the paper's stop rule on the raw cost (change < 1e-3 or rise > 1e-3, cap K/2 = 50 epochs, the LAST iterate is returned),
# no sensor noise in the tuning step, no +-25 % trust region (gains stay positive: they are exp(phi) times the defaults), plain Adam lr from DIFFCOTUNE_LR (Stage 8 step 1c), 6 rounds. 'ours' = the frozen method of Stages 3-7, now with 6 rounds (decision 8).
METHOD = os.environ.get('DIFFCOTUNE_METHOD', 'ours')
assert METHOD in ('ours', 'paper', 'ours2', 'ours21'), METHOD
METHOD_SETTINGS = {'ours': dict(lr=0.01, best=True, states=('p', 'v', 'q'), gain_limit=0.25, noise=True, paper_stop=False, n_rounds=6),
                   'paper': dict(lr=float(os.environ.get('DIFFCOTUNE_LR', '0.01'))          # Stage 8 step 1c: 0.01 chosen by the probe rule (S0, real error after round 1: 1e-3 18.31, 3e-3 17.67, 1e-2 17.24 cm)
                           , best=False, states=('p', 'v', 'q', 'w'), gain_limit=None, noise=False, paper_stop=True, n_rounds=6),
                   # Protocol v2 (user decision 23 Nov, docs/diffcotune_decisions_2026-11-23.md): 'ours' with the cost ||p - p*||^2 + tr(I - R*^T R)/2 (costs.TASK_FORM 'att'), J_sysId states p, v, q, w and the RPM delay fitted for S1 / S3 (FIX_RD default off); everything else as 'ours'
                   'ours2': dict(lr=0.01, best=True, states=('p', 'v', 'q', 'w'), gain_limit=0.25, noise=True, paper_stop=False, n_rounds=6),
                   # Protocol v2.1 (user decision 23 Nov evening, docs/diffcotune_decisions_2026-11-23.md decision 4): ours2 with the gain step limited to +-10 % per round, every round (DiffTune trust region); everything else as ours2
                   # linear_limit: theta_new in [(1 - gain_limit), (1 + gain_limit)] x theta_l (log bounds [log 0.9, log 1.1], asymmetric), exactly DiffTune's +-10 %
                   'ours21': dict(lr=0.01, best=True, states=('p', 'v', 'q', 'w'), gain_limit=0.10, linear_limit=True, noise=True, paper_stop=False, n_rounds=6)}
N_BETA = 5 if CTRL in ('S1', 'S3') else 4          # S1 / S3 carry the rpm delay as a fifth beta (decision 5b.2 of the plan)
# Stage 5c, RPM delay fixed (user decision, 14 Nov 2026): DIFFCOTUNE_FIX_RD=1 keeps the fifth beta (RPM delay) of S1 / S3 at the calibration (psi = 0, 4.0502 ms) and fits only the other four; the model still has N_BETA = 5 entries. Default off (= all earlier results).
FIX_RD = os.environ.get('DIFFCOTUNE_FIX_RD', '0') == '1' and N_BETA == 5
PSI_FIT_IDX = np.arange(NG, NG + N_BETA - (1 if FIX_RD else 0))             # the beta entries the fit moves


def model():
    import importlib
    return importlib.import_module(MODEL_MODULES[CTRL])


GAIN_NAMES = list(controllers.FBL_GAIN_NAMES if CTRL == 'FBL' else controllers.TREE_GAIN_NAMES)
GAIN_DEFAULT = np.array([(controllers.FBL_DEFAULT_GAINS if CTRL == 'FBL' else controllers.TREE_DEFAULT_GAINS)[k] for k in GAIN_NAMES])
ALL_STATES = ('p', 'v', 'q', 'w')          # Stage 3 J_sysId: position, velocity, attitude, body rates
BETA_NAMES = ['thrust_gain', 'motor_lag_ms', 'downwash_scale', 'plume_scale']
SCORE_AFTER_S = config.SCORE_AFTER_S
CRASH_TILT_DEG = config.CRASH_TILT_DEG['fbl' if CTRL == 'FBL' else 'tree']

# Stage 7 (user decision 15 Nov): the tuning set has FIVE scenarios: A1, A8, CIRCLE, FIG8 and A4 cell 1 (study cell 0 of A4: dz 0.4, speed 0.35, offset 0.125, line), test = A4 cell 2 (held out; A4 cell 1 is in-sample) and OVAL (frsim only, not flyable at the pad).
# DIFFCOTUNE_TUNING_SET=4 gives the Stage 3-6 set (four scenarios, test A4 cells 1 and 2 and OVAL) for checks that must reproduce earlier results. Default: 5.
TUNING_SET = os.environ.get('DIFFCOTUNE_TUNING_SET', '5')
assert TUNING_SET in ('4', '5'), TUNING_SET
TUNING = [(s, tuning_cells(s)[0]) for s in ('A1', 'A8', 'CIRCLE', 'FIG8')] + ([('A4', study_cells('A4')[0])] if TUNING_SET == '5' else [])
TEST = ([('A4', study_cells('A4')[1]), ('OVAL', study_cells('OVAL')[0])] if TUNING_SET == '5' else [('A4', study_cells('A4')[0]), ('A4', study_cells('A4')[1]), ('OVAL', study_cells('OVAL')[0])])
P1 = dict(overrides={'thrust_gain': 'x0.8', 'motor_lag_ms': 45.0, 'downwash_scale': 'x1.3', 'plume_scale': 'x0.7'}, variant='nominal')
P2 = dict(overrides=P1['overrides'], variant='md10')           # P1 plus the measured state delay of 10 ms, which no beta covers
P1RD = dict(overrides=dict(P1['overrides'], rpm_delay_ms=8.0), variant='nominal')       # Stage 5: P1 plus an rpm delay of 8 ms (plan dry-run value) instead of the calibrated 4.05 ms
PLANTS = {'P1': P1, 'P2': P2, 'P1RD': P1RD}
PSI_TRUE = np.log([0.8, 45.0 / 30.0, 1.3, 0.7])                 # true beta of P1 / P2 as log-factors relative to the calibration
RD_TRUE_MS = 8.0                                                  # Stage 5: true rpm delay of P1RD
if N_BETA == 5:
    PSI_TRUE = np.r_[PSI_TRUE, np.log(RD_TRUE_MS / config.CALIBRATED_PLANT.rpm_delay_ms)]


# ---------------------------------------------------------------------------------------------------------- worker side
def _w_init():
    import torch
    torch.set_num_threads(int(os.environ.get('DIFFCOTUNE_THREADS', '2')))      # Stage 3c C2: threads per worker (default 2 as before)
    sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))          # lab_fbl bundle


def worker_rollout(args):
    """(kind, scenario, cell, x (14,), traces) -> (J, gradient (14,)) or (J, None) for the *_fwd kinds. kind: task | sysid (+ _fwd)."""
    kind, scen, cell, x, traces = args[:5]
    force_fwd_mode = kind.endswith('_F')          # Stage 5b: kind 'task_F' / 'sysid_F' = forward-mode gradient whatever GRAD_MODE is (checks and timing); 'task_R' / 'sysid_R' = reverse
    force_rev_mode = kind.endswith('_R')
    force_comp_fwd = kind.endswith('_C')          # Stage 5c: compiled forward sensitivity (fsens.py) for all parameters, any scenario, task / sysid, with or without noise
    if force_fwd_mode or force_rev_mode or force_comp_fwd:
        kind = kind[:-2]
    states = args[5] if len(args) > 5 else ALL_STATES
    noise_seeds = args[6] if len(args) > 6 else None        # Stage 3d (variant A): task cost with frsim's sensor noise, one row per seed
    import torch
    import costs as C
    import ingest
    S = model()
    ref = R.build(scen, cell)
    fwd = kind.endswith('_fwd')
    mixed_a1 = GRAD_MODE in ('mixed', 'mixed2') and kind == 'sysid' and scen == 'A1' and not force_rev_mode and not force_fwd_mode and not fwd
    mixed_task_a1 = GRAD_MODE == 'mixed2' and kind == 'task' and scen == 'A1' and not force_rev_mode and not force_fwd_mode and not fwd          # Stage 7
    cfwd_all = GRAD_MODE == 'cfwd' and not force_rev_mode and not force_fwd_mode and not fwd          # Stage 7
    if (force_comp_fwd or mixed_a1 or mixed_task_a1 or cfwd_all) and not fwd:
        n_all = np.asarray(x).shape[0]
        if CTRL == 'FBL':          # Stage F2: forward sensitivity of the FBL model (fbl/fsens_fbl.py); the S0-S3 path below is unchanged
            sys.path.insert(0, str(HERE.parent / 'fbl')); import fsens_fbl
            return fsens_fbl.gradient_loop(ref, ref.scenario_s, kind, x, range(n_all) if force_comp_fwd else (range(NG) if (mixed_task_a1 or (cfwd_all and kind == 'task')) else range(NG, n_all)), traces=traces, states=states, noise_seeds=noise_seeds, model=S, crash_guard=MODEL_CRASH_GUARD)
        import fsens
        return fsens.gradient(CTRL, ref, ref.scenario_s, kind, x, range(n_all) if force_comp_fwd else (range(NG) if (mixed_task_a1 or (cfwd_all and kind == 'task')) else range(NG, n_all)), traces=traces, states=states, noise_seeds=noise_seeds, model=S)
    if (force_fwd_mode or (GRAD_MODE == 'forward' and not force_rev_mode)) and not fwd:
        return _worker_rollout_forward(kind, scen, ref, x, traces, states, noise_seeds, S)
    grad = (not fwd) or bool(noise_seeds)          # the compiled CPU graph of several rows needs autograd on even for the cost alone (Stage 3c: Inductor inference bug)
    z = torch.tensor(np.asarray(x)[None], dtype=torch.float64, requires_grad=grad)
    with torch.set_grad_enabled(grad):
        if kind.startswith('task') and noise_seeds:
            nz = np.stack([S.frsim_noise(sd, ref.n_ticks) for sd in noise_seeds], 1)
            out = S.rollout(ref, z[:, :NG].expand(len(noise_seeds), NG), z[:, NG:].expand(len(noise_seeds), z.shape[1] - NG), compile=True, noise=nz)
            Js = [C.j_task(out, ref.scenario_s).mean()]          # mean over the noise seeds (rows)
        elif kind.startswith('task'):
            out = S.rollout(ref, z[:, :NG], z[:, NG:], compile=True)
            Js = [C.j_task(out, ref.scenario_s).sum()]
        else:
            out = S.rollout(ref, z[:, :NG], z[:, NG:], compile=True)
            Js = [C.j_sysid(out, ingest.on_grid(ingest.from_trace(tr), out['t']), ref.scenario_s, states=states).sum() / len(traces) for tr in traces]
    J = sum(Js)
    if fwd:
        return float(J), None
    for i, Ji in enumerate(Js):         # one backward per trace (same gradient as the sum, one graph at a time)
        Ji.backward(retain_graph=i < len(Js) - 1)
    return float(J), z.grad[0].numpy().copy()


def _worker_rollout_forward(kind, scen, ref, x, traces, states, noise_seeds, S):
    """Stage 5b: the same (J, gradient) as worker_rollout, gradient by forward mode (jacfwd = one jvp tangent per parameter, batched by vmap, eager block)."""
    import torch
    from torch.func import jacfwd
    import costs as C
    import ingest
    nz = np.stack([S.frsim_noise(sd, ref.n_ticks) for sd in noise_seeds], 1) if (kind.startswith('task') and noise_seeds) else None
    tg = None if kind.startswith('task') else [ingest.from_trace(tr) for tr in traces]

    def f(z):
        if nz is not None:
            out = S.rollout(ref, z[:, :NG].expand(len(noise_seeds), NG), z[:, NG:].expand(len(noise_seeds), z.shape[1] - NG), compile=False, noise=nz)
            J = C.j_task(out, ref.scenario_s).mean()
        elif kind.startswith('task'):
            out = S.rollout(ref, z[:, :NG], z[:, NG:], compile=False)
            J = C.j_task(out, ref.scenario_s).sum()
        else:
            out = S.rollout(ref, z[:, :NG], z[:, NG:], compile=False)
            J = sum(C.j_sysid(out, ingest.on_grid(t_, out['t']), ref.scenario_s, states=states).sum() / len(traces) for t_ in tg)
        return J, J.detach()
    z = torch.tensor(np.asarray(x)[None], dtype=torch.float64)
    with torch.no_grad():
        jac, J = jacfwd(f, has_aux=True)(z)
    return float(J), jac.reshape(-1).numpy().copy()


def worker_a4_tilt(args):
    """Stage F2h: (scenario, cell, x) -> (max tilt deg in 0 < t <= scenario_s, crash bool, onset s or None) of the noise-free model rollout at x."""
    scen, cell, x = args
    import torch
    S = model(); ref = R.build(scen, cell); x = np.asarray(x, float)
    with torch.no_grad(): o = S.rollout(ref, x[None, :NG], x[None, NG:], compile=True)
    t = np.asarray(o['t']); tilt = S.tilt_deg(o['q'][:, 0]).numpy(); w = (t > 0) & (t <= ref.scenario_s); hit = np.where(tilt[w] >= S.TILT_CRASH_DEG)[0]
    return float(tilt[w].max()), bool(len(hit)), (float(t[w][hit[0]]) if len(hit) else None)


def worker_fly(args):
    """(scenario, cell, gains dict, plant spec, seed) -> (state trace, stable, max tilt deg in the scenario part)."""
    scen, cell, gains, plant, seed = args
    from frsim.episode import EpisodeConfig, run_episode
    p = config.plant_with(plant['overrides'])
    r = run_episode(EpisodeConfig(CTRL, scen, cell, gains, plant['variant'], seed, plant=p, noise=True, record_state=True))
    return r.state_trace, bool(r.stable), float(r.tilt_max_deg)


# ----------------------------------------------------------------------------------------------------------- main side
class Pool:
    def __init__(self, n=None, states=ALL_STATES, noise_seeds=None):
        n = len(TUNING) if n is None else n          # Stage 7: one worker per tuning scenario (5)
        n = min(n, int(os.environ['DIFFCOTUNE_POOL'])) if os.environ.get('DIFFCOTUNE_POOL') else n  # F2b: fewer workers (memory); results do not depend on n (independent tasks, chunksize 1)
        self.states = tuple(states); self.noise_seeds = tuple(noise_seeds) if noise_seeds else None
        self.pool = mp.get_context('spawn').Pool(n, initializer=_w_init, maxtasksperchild=(int(os.environ['DIFFCOTUNE_MAXTASKS']) if os.environ.get('DIFFCOTUNE_MAXTASKS') else None))   # F2j: worker recycling (memory growth in the workers); tasks are independent, results do not depend on it
        if RULE_B_CELLS: print('rule B active: cells %s' % list(RULE_B_CELLS), flush=True)          # Stage F2g
        self.drop_log = []          # Stage F2f: one entry per guarded rollouts() call (kind, dropped cells); empty when the guard is off
        self.n = n

    def close(self):
        self.pool.close(); self.pool.join()

    def rollouts(self, kind, x, traces_by_scen, scen_list=TUNING):
        """Mean cost and mean gradient over the scenarios of scen_list (equal weights)."""
        res = self.pool.map(worker_rollout, [(kind, s, c, x, traces_by_scen.get(i) if traces_by_scen else None, self.states, rule_b_seeds(kind, s, self.noise_seeds)) for i, (s, c) in enumerate(scen_list)], chunksize=1)
        if MODEL_CRASH_GUARD and not kind.endswith('_fwd'):          # Stage F2f
            J, g, dropped = guard_mean(res, scen_list, kind); self.drop_log.append(dict(kind=kind, dropped=dropped)); return J, g
        J = float(np.mean([r[0] for r in res]))
        g = None if res[0][1] is None else np.mean([r[1] for r in res], axis=0)
        return J, g

    def noisy_cells_J(self, x, seeds=None):
        """Stage F2g monitoring (value only, no gradient, no effect on tuning): the NOISY task cost of the rule-B cells at x, mean over the noise seeds (default: the pool's tuning seeds). {} if rule B is off or there are no seeds."""
        seeds = self.noise_seeds if seeds is None else tuple(seeds)
        if not RULE_B_CELLS or not seeds: return {}
        todo = [(s, c) for s, c in TUNING if s in RULE_B_CELLS]
        res = self.pool.map(worker_rollout, [('task_fwd', s, c, x, None, self.states, seeds) for s, c in todo], chunksize=1)
        return {s: float(r[0]) for (s, c), r in zip(todo, res)}

    def fit_rule_a4(self, x, scen_idx):
        """Stage F2h: scen_idx = indices into TUNING of the fit set. Returns (kept indices, decision dict): A4 cells excluded when the noise-free model rollout of one of them crashes at x."""
        a4 = [i for i in scen_idx if TUNING[i][0] == 'A4']
        if not a4: return list(scen_idx), dict(a4_in_fit=False)
        res = self.pool.map(worker_a4_tilt, [(TUNING[i][0], TUNING[i][1], x) for i in a4], chunksize=1)
        tilt = max(r[0] for r in res); crash = any(r[1] for r in res)
        excl = crash or FIT_RULE_A4_MODE == 'always'          # Stage F2i: 'always' excludes A4 in every round (the model tilt is still logged)
        return ([i for i in scen_idx if i not in a4] if excl else list(scen_idx)), dict(a4_in_fit=True, a4_max_tilt=tilt, a4_crash=crash, excluded=excl, a4_onset_s=[r[2] for r in res], mode=FIT_RULE_A4_MODE)

    def fly(self, jobs):
        return self.pool.map(worker_fly, jobs, chunksize=1)


def gains_of(phi):
    return {k: float(v * np.exp(p)) for k, v, p in zip(GAIN_NAMES, GAIN_DEFAULT, phi)}


def task_window(t, scenario_s):
    return (t > SCORE_AFTER_S) & (t <= scenario_s)


def flight_cost(trace, scenario_s):
    """(mean squared 3-D position error [m^2], mean squared z error [m^2]) over the task window of a state trace."""
    t = trace[:, 0]; m = task_window(t, scenario_s)
    e = trace[m, 1:4] - trace[m, 14:17]
    return float((e * e).sum(-1).mean()), float((e[:, 2] ** 2).mean())


def flight_cost_ref(trace, scen, cell):
    """(cost, z cost, extra) of a simulated flight: v1 = flight_cost (extra = {}); protocol v2 (costs.TASK_FORM 'att') = position + attitude cost, extra = dict(pos_cost, att_cost)."""
    import costs as C
    ref = R.build(scen, cell)
    if C.TASK_FORM != 'att':
        return flight_cost(trace, ref.scenario_s) + ({},)
    tc = C.trace_cost(trace, ref, ref.scenario_s); return tc['cost'], tc['z'], dict(pos_cost=tc['pos'], att_cost=tc['att'])


def floor_failed(trace, scenario_s):
    """Stage 3d floor rule: the mean z of the scored part is < 50 % of the mean reference z (the drone stays on the floor). Reported for every flight; it
    does not trigger a repeat (only the tilt rule does, as before)."""
    t = trace[:, 0]; m = task_window(t, scenario_s)
    return bool(trace[m, 3].mean() < 0.5 * trace[m, 16].mean())


def fly_set(pool, phi, plant, scen_list, seeds, max_tries=3):
    """One flight per scenario with the gains exp(phi) * defaults. A crashed flight (tilt >= 70 deg in the scenario part) is repeated with
    another noise seed and is not used (plan section 4 Stage 4); returns list of dict(trace, cost, z_cost, seed, tries, crashed)."""
    gains = gains_of(phi); out = []
    todo = list(range(len(scen_list))); tries = {i: 0 for i in todo}; final = {}
    while todo:
        jobs = [(scen_list[i][0], scen_list[i][1], gains, plant, seeds[i] + 1000 * tries[i]) for i in todo]
        res = pool.fly(jobs); nxt = []
        for i, (tr, stable, tilt) in zip(todo, res):
            tries[i] += 1
            c, cz, ex = flight_cost_ref(tr, *scen_list[i])
            final[i] = dict(trace=tr, cost=c, z_cost=cz, **ex, floor=floor_failed(tr, R.build(*scen_list[i]).scenario_s), seed=jobs[todo.index(i)][4], tries=tries[i], crashed=not stable, tilt=tilt)
            if not stable and tries[i] < max_tries:
                nxt.append(i)
        todo = nxt
    return [final[i] for i in range(len(scen_list))]


# Stage 8d (user decision 16 Nov, option C): DIFFCOTUNE_DRY_STRICT=1 runs the dry run with the lab's flight rule and rule R3 (a flight is usable when it did not crash and is not a floor flight;
# a not usable flight is repeated with theta_l, at most 2 repeats, seed + 1000 x tries; the beta fit uses the usable flights only; a scenario with 3 failed attempts gets one fallback flight with
# theta_best (not used for the fit, the cost or theta_best); a set with such a scenario is not eligible for keep-best). Default 0 = the old behaviour, bit-identical.
STRICT = os.environ.get('DIFFCOTUNE_DRY_STRICT', '0') == '1'
RESTART_BEST = os.environ.get('DIFFCOTUNE_RESTART_BEST', '0') == '1'          # Stage 8e rule RS (user decision 17 Nov), only with DIFFCOTUNE_DRY_STRICT=1: an R3 round restarts the tuning step from theta_best; two R3 rounds in a row stop the loop (result theta_best). Default 0 = Stage 8d, bit-identical
EXT_MAX = 2          # Stage 8d2: extension rounds in strict mode (user decision 16 Nov)


def fly_set_strict(pool, phi, plant, scen_list, seeds, max_tries=3):
    """Stage 8d: per scenario the list of all attempts (dict(trace, cost, z_cost, floor, crashed, tilt, seed, tries, usable)); the attempts of one scenario stop at the first usable one or after max_tries."""
    gains = gains_of(phi); att = {i: [] for i in range(len(scen_list))}; todo = list(att)
    while todo:
        jobs = [(scen_list[i][0], scen_list[i][1], gains, plant, seeds[i] + 1000 * len(att[i])) for i in todo]
        res = pool.fly(jobs); nxt = []
        for i, job, (tr, stable, tilt) in zip(todo, jobs, res):
            sc = R.build(*scen_list[i]).scenario_s; c, cz, ex = flight_cost_ref(tr, *scen_list[i]); fl_ = floor_failed(tr, sc)
            att[i].append(dict(trace=tr, cost=c, z_cost=cz, **ex, floor=fl_, seed=job[4], tries=len(att[i]) + 1, crashed=not stable, tilt=tilt, usable=bool(stable and not fl_)))
            if not att[i][-1]['usable'] and len(att[i]) < max_tries:
                nxt.append(i)
        todo = nxt
    return [att[i] for i in range(len(scen_list))]


def round_cost(flights):
    """Real cost of a gain set: mean over the scenarios of the mean squared 3-D error [m^2]; 3-D RMS and z RMS in cm."""
    c = float(np.mean([f['cost'] for f in flights])); cz = float(np.mean([f['z_cost'] for f in flights]))
    cp = float(np.mean([f.get('pos_cost', f['cost']) for f in flights]))          # protocol v2 (ours2): cost = position + attitude part; the 3-D RMS stays the position part (v1: pos_cost = cost)
    ca = float(np.mean([f['att_cost'] for f in flights])) if all(f.get('att_cost') is not None for f in flights) else None
    return dict(cost=c, rms3d_cm=100 * cp ** 0.5, **({} if ca is None else dict(pos_cost=cp, att_cost=ca)), z_rms_cm=100 * cz ** 0.5, crashed=int(sum(f['crashed'] for f in flights)), floor=int(sum(f['floor'] for f in flights)), tries=[f['tries'] for f in flights])


def adam_inner(eval_fn, x0, idx, lr, K2=50, checks=None, check_fn=None, label='', stop=True, best=False, limit=None, paper_stop=False):
    """Adam on the coordinates idx of x (others fixed), at most K2 epochs. eval_fn(x) -> (J, gradient). Stop rule of the paper (p. 4) on the
    cost normalised by its value at the start of the loop: stop when |dJn| < 1e-3 or Jn rose by more than 1e-3; the iterate whose cost
    triggered the stop is returned (the paper returns the last iterate, also after a rise). A non-finite cost stops the loop and returns the
    previous iterate (not stated in the paper). best=True (Stage 3b, spec deviation 8; needs stop=False): K2 updates are always done, the
    final iterate is evaluated as well (K2 + 1 evaluations), the iterate with the lowest cost is returned and `best_epoch` is its index. Adam: beta1 0.9, beta2 0.999, eps 1e-8, state reset at the start of the loop."""
    if paper_stop:
        return _adam_paper(eval_fn, x0, idx, lr, K2, label, limit)
    if best:
        return _adam_best(eval_fn, x0, idx, lr, K2, checks, check_fn, label, limit)
    x = np.array(x0, float); m = np.zeros(len(idx)); v = np.zeros(len(idx)); log = []; J0 = None; Jn_prev = None; x_prev = x.copy(); reason = 'max epochs'
    for k in range(K2):
        t0 = time.time()
        J, g = eval_fn(x)
        if not np.isfinite(J) or not np.all(np.isfinite(g[idx])):
            x = x_prev; reason = 'non-finite'; break
        if J0 is None:
            J0 = J
        Jn = J / J0
        rec = dict(k=k, J=J, Jn=Jn, x=x[idx].tolist(), g=g[idx].tolist(), seconds=time.time() - t0)
        if checks and k in checks and check_fn is not None:
            rec['fd_check'] = check_fn(x, idx)
        log.append(rec)
        if stop and k >= 1:
            if abs(Jn - Jn_prev) < 1e-3:
                reason = 'converged'; break
            if Jn > Jn_prev + 1e-3:
                reason = 'rose'; break
        m = 0.9 * m + 0.1 * g[idx]; v = 0.999 * v + 0.001 * g[idx] ** 2
        mh = m / (1 - 0.9 ** (k + 1)); vh = v / (1 - 0.999 ** (k + 1))
        x_prev = x.copy(); Jn_prev = Jn
        x = x.copy(); x[idx] = x[idx] - lr * mh / (np.sqrt(vh) + 1e-8)
    return x, dict(label=label, epochs=len(log), reason=reason, J0=J0, log=log)


def _jn_best(rf):
    """Stage 4b: normalised cost at the returned iterate ('J_best' / 'J0', 'best_epoch'), as text; the printed 'Jn' of the last epoch is not the cost of the returned iterate when best=True."""
    if rf.get('J_best') is None or not rf.get('J0'):
        return 'n/a (best=False: the last iterate is returned)'
    return '%.3f (epoch %d)' % (rf['J_best'] / rf['J0'], rf['best_epoch'])


def _limit_box(x0, idx, limit):
    """Box around the starting point for the projected Adam step: limit None / 0 = no box (lo = hi = x0, unused); a float w = symmetric log half width [x0 - w, x0 + w] (ours, ours2: w = log 1.25);
    a tuple (a, b) = log offsets [x0 + a, x0 + b] (protocol v2.1 'ours21': (log 0.9, log 1.1) = theta_new in [0.9, 1.1] x theta, DiffTune's linear +-10 %)."""
    x0 = np.array(x0, float)[idx]
    if isinstance(limit, (tuple, list)): return x0 + limit[0], x0 + limit[1]
    return x0 - (limit or 0), x0 + (limit or 0)


def _adam_paper(eval_fn, x0, idx, lr, K2, label, limit=None):
    """Stage 4e (T1): the literal stop rule of the paper (arXiv 2505.24068, p. 4, Alg. 2 and 3) on the RAW cost in SI units (no normalisation):
    stop when |J_k - J_{k-1}| < 1e-3 or J_k > J_{k-1} + 1e-3 (k >= 1); the LAST iterate is returned, i.e. the iterate x_k whose cost J_k triggered the
    stop, also after a rise (the paper returns (beta_k, theta_i)). At most K2 epochs; if no stop fires the iterate after K2 updates is not evaluated
    (the last evaluated iterate x_{K2-1} is returned). Same Adam (beta1 0.9, beta2 0.999, eps 1e-8, reset per loop) and the same projection onto
    +-limit (log half width) as _adam_best. Non-finite cost: previous iterate (not stated in the paper). `epochs` = number of cost evaluations (rollouts)."""
    hits = np.zeros(len(idx), int); lo, hi = _limit_box(x0, idx, limit)
    x = np.array(x0, float); m = np.zeros(len(idx)); v = np.zeros(len(idx)); log = []; J0 = None; J_prev = None; x_prev = x.copy(); reason = 'max epochs'
    for k in range(K2):
        t0 = time.time()
        J, g = eval_fn(x)
        if not np.isfinite(J) or not np.all(np.isfinite(g[idx])):
            x = x_prev; reason = 'non-finite'; break
        if J0 is None:
            J0 = J
        log.append(dict(k=k, J=J, Jn=J / J0, x=x[idx].tolist(), g=g[idx].tolist(), seconds=time.time() - t0))
        if k >= 1:
            if abs(J - J_prev) < 1e-3:
                reason = 'converged |dJ| < 1e-3'; break
            if J > J_prev + 1e-3:
                reason = 'rose dJ > 1e-3'; break
        m = 0.9 * m + 0.1 * g[idx]; v = 0.999 * v + 0.001 * g[idx] ** 2
        mh = m / (1 - 0.9 ** (k + 1)); vh = v / (1 - 0.999 ** (k + 1))
        x_prev = x.copy(); J_prev = J
        x = x.copy(); x[idx] = x[idx] - lr * mh / (np.sqrt(vh) + 1e-8)
        if limit:
            xc = np.clip(x[idx], lo, hi); hits += (xc != x[idx]); x[idx] = xc
    return x, dict(label=label, epochs=len(log), reason=reason, J0=J0, J_end=float(log[-1]['J']) if log else None, best_epoch=None, J_best=None, log=log, limit=limit, hits=hits.tolist(), paper_stop=True)


def _adam_best(eval_fn, x0, idx, lr, K2, checks, check_fn, label, limit=None):
    """limit (Stage 3d, deviation 11): None, or the half width w = log(1.25) of a box around the starting point x0[idx] (the flown gains theta_l); after every
    Adam step the coordinates are projected onto [x0 - w, x0 + w] (projected Adam). `hits` = per coordinate the number of projected steps on which the
    projection changed the value."""
    hits = np.zeros(len(idx), int); lo, hi = _limit_box(x0, idx, limit)
    x = np.array(x0, float); m = np.zeros(len(idx)); v = np.zeros(len(idx)); log = []; J0 = None; reason = 'max epochs'
    bx, bJ, bk = x.copy(), np.inf, -1
    for k in range(K2 + 1):
        t0 = time.time()
        J, g = eval_fn(x)
        if not np.isfinite(J) or not np.all(np.isfinite(g[idx])):
            reason = 'non-finite'; break
        if J0 is None:
            J0 = J
        rec = dict(k=k, J=J, Jn=J / J0, x=x[idx].tolist(), g=g[idx].tolist(), seconds=time.time() - t0)
        if checks and k in checks and check_fn is not None:
            rec['fd_check'] = check_fn(x, idx)
        log.append(rec)
        if J < bJ:
            bx, bJ, bk = x.copy(), J, k
        if k == K2:
            break
        m = 0.9 * m + 0.1 * g[idx]; v = 0.999 * v + 0.001 * g[idx] ** 2
        mh = m / (1 - 0.9 ** (k + 1)); vh = v / (1 - 0.999 ** (k + 1))
        x = x.copy(); x[idx] = x[idx] - lr * mh / (np.sqrt(vh) + 1e-8)
        if limit:
            xc = np.clip(x[idx], lo, hi); hits += (xc != x[idx]); x[idx] = xc
    return bx, dict(label=label, epochs=len(log), reason=reason, J0=J0, best_epoch=bk, J_best=float(bJ), log=log, limit=limit, hits=hits.tolist())


def fd_check(pool, kind, x, idx, traces, h=1e-6, which=(1, 3)):
    """Central finite difference of the combined cost with respect to x[idx[which]] vs the autograd gradient at the same point."""
    J, g = pool.rollouts(kind, x, traces)
    out = []
    for w in which:
        i = idx[w]
        xp = np.array(x, float); xm = xp.copy(); xp[i] += h; xm[i] -= h
        fp, _ = pool.rollouts(kind + '_fwd', xp, traces); fm, _ = pool.rollouts(kind + '_fwd', xm, traces)
        out.append(dict(param=i, autograd=float(g[i]), fd=float((fp - fm) / (2 * h))))
    return out


RESUME_STATE = os.environ.get('DIFFCOTUNE_RESUME_STATE')          # Stage F2k: path of a per-round state file (default off = nothing changes). After every round the complete loop state is written; a restart with the same file continues bit-identically with the next round.


def _x_sha(x):
    import hashlib
    return hashlib.sha256(np.ascontiguousarray(np.asarray(x, dtype=np.float64)).tobytes()).hexdigest()


def _save_resume_state(path, rec, x, keep, prev_r3, rs_stop, nr, ext, l, fp):
    st = dict(fingerprint=fp, l=l, x=np.asarray(x, dtype=np.float64).tolist(), x_sha=_x_sha(x), keep=keep, prev_r3=bool(prev_r3), rs_stop=bool(rs_stop), nr=nr, ext=ext, n_rounds_done=len(rec['rounds']), rec=rec)
    tmp = str(path) + '.tmp'; jdump(st, tmp); os.replace(tmp, str(path))


def _load_resume_state(path, fp):
    st = json.load(open(path))
    assert json.loads(json.dumps(st['fingerprint'], default=str)) == json.loads(json.dumps(fp, default=str)), 'resume state: settings differ from the run that wrote it: %s vs %s' % (st['fingerprint'], fp)
    x = np.array(st['x'], dtype=np.float64)
    assert _x_sha(x) == st['x_sha'], 'resume state: x does not match its checksum'
    assert st['n_rounds_done'] == len(st['rec']['rounds']) == st['l'] + 1, 'resume state: round count does not match'
    assert st['rec']['rounds'][-1]['round'] == st['l'], 'resume state: last round index does not match'
    return st, x


def run_loop(pool, plant, method, lr, n_rounds=6, extra_final_flight=False, checks_rounds=(), check_epochs=(0, 10, 30), log=print, stop=True, best=False, skip_last_fit=False, gain_limit=None, noise_seeds_of=None, on_round=None, seed_base=0, paper_stop=False, trace_fn=None, stop_after=None):
    """method: 'cotune' (fit beta then tune theta every round) or 'tune_only' (theta tuned in the unfitted model, beta0). Rounds l = 0 ... n_rounds-1
    fly theta_l; the update after the last round is only computed when `extra_final_flight` (pilot: its cost is the criterion) or, for the
    fit, to report beta after the last round. Returns the record dict."""
    x = np.zeros(NG + N_BETA); rec = dict(plant=plant, method=method, lr=lr, stop=stop, best_iterate=best, states=list(pool.states), rounds=[]); keep = None   # keep = keep-best over the flown gain sets (Stage 3d: renamed, it used to shadow the flag `best`)
    phi_idx = np.arange(NG); psi_idx = PSI_FIT_IDX
    prev_r3 = False; rs_stop = False          # Stage 8e rule RS state
    nr = n_rounds; ext = 0          # Stage 8d2: nr = number of planned rounds; in strict mode up to EXT_MAX extension rounds (l = 6, 7) are added while no flown set is eligible
    l = -1
    _fp = dict(ctrl=CTRL, variant=plant['variant'], method=method, lr=lr, n_rounds=n_rounds, extra_final_flight=extra_final_flight, strict=STRICT, restart_best=RESTART_BEST, guard=MODEL_CRASH_GUARD, fit_rule_a4=FIT_RULE_A4_MODE, rule_b=list(RULE_B_CELLS),
               seed_base=seed_base, skip_last_fit=skip_last_fit, gain_limit=gain_limit, best=best, stop=stop, paper_stop=paper_stop)          # Stage F2k: what must be the same for a resume
    if RESUME_STATE and os.path.exists(RESUME_STATE):          # Stage F2k: continue after the last finished round
        _st, x = _load_resume_state(RESUME_STATE, _fp)
        rec = _st['rec']; keep = _st['keep']; prev_r3 = _st['prev_r3']; rs_stop = _st['rs_stop']; nr = _st['nr']; ext = _st['ext']; l = _st['l']
        log('F2k resume: state of round %d verified (settings equal, checksum of x, %d rounds), continuing with round %d' % (l, len(rec['rounds']), l + 1))
    while True:
        l += 1
        if l >= nr + (1 if extra_final_flight else 0): break          # same count as the old range(n_rounds + extra) when nr is not extended
        t0 = time.time()
        if STRICT:          # Stage 8d: lab flight rule + R3 (see the comment at STRICT); fl = the last attempt of every scenario ("as flown", the old definition of the real cost)
            seeds_l = [seed_base + 10 * l + i for i in range(len(TUNING))]
            att = fly_set_strict(pool, x[:NG], plant, TUNING, seeds_l); used = [next((a for a in at if a['usable']), None) for at in att]
            fl = [at[-1] for at in att]; r3 = [i for i, u in enumerate(used) if u is None]; fb = {}
            if r3 and keep is not None and keep.get('eligible', True):          # R3 fallback flight with theta_best (round 0: no theta_best yet, no fallback); not used for the fit, the cost or theta_best
                fres = pool.fly([(TUNING[i][0], TUNING[i][1], gains_of(np.array(keep['phi'])), plant, seeds_l[i] + 1000 * 3) for i in r3])
                for i, (tr_, st_, ti_) in zip(r3, fres):
                    sc_ = R.build(*TUNING[i]).scenario_s; c_, cz_ = flight_cost(tr_, sc_)
                    fb[i] = dict(scenario=TUNING[i][0], theta_round=keep['round'], cost=c_, z_cost=cz_, floor=floor_failed(tr_, sc_), crashed=not st_, tilt=ti_, seed=seeds_l[i] + 1000 * 3, used=False)
            uf = [u for u in used if u is not None]
            rcu = dict(cost=float(np.mean([u['cost'] for u in uf])), rms3d_cm=100 * float(np.mean([u['cost'] for u in uf])) ** 0.5, z_rms_cm=100 * float(np.mean([u['z_cost'] for u in uf])) ** 0.5, n_used=len(uf)) if uf else None
        else:
            fl = fly_set(pool, x[:NG], plant, TUNING, [seed_base + 10 * l + i for i in range(len(TUNING))])      # Stage 3e: seed_base 100 for the new flight seeds (default 0 = Stage 3b to 3d)
        rc = round_cost(fl)
        r = dict(round=l, phi=x[:NG].tolist(), psi=x[NG:].tolist(), real=rc, seconds_fly=time.time() - t0,
                 flights=[dict(scenario=TUNING[i][0], cost=f['cost'], z_cost=f['z_cost'], floor=f['floor'], crashed=f['crashed'], tries=f['tries'], seed=f['seed']) for i, f in enumerate(fl)])   # Stage 3d: per flight
        if STRICT:          # Stage 8d: keep-best over the ELIGIBLE sets (no scenario with 3 failed attempts), cost = mean over the used flights
            r['strict'] = True; r['real_used'] = rcu; r['eligible'] = not r3; r['r3_scenarios'] = [TUNING[i][0] for i in r3]
            r['flights'] = [dict(f_, attempts=[dict(tries=a['tries'], cost=a['cost'], rms3d_cm=100 * a['cost'] ** 0.5, floor=a['floor'], crashed=a['crashed'], tilt=a['tilt'], seed=a['seed'], used=a is used[i]) for a in att[i]], used_attempt=(used[i]['tries'] if used[i] is not None else None), failed_all=used[i] is None,
                                 fallback=({k: v for k, v in fb[i].items()} if i in fb else None)) for i, f_ in enumerate(r['flights'])]
            if not r3 and (keep is None or rcu['cost'] <= keep['cost']):
                keep = dict(cost=rcu['cost'], round=l, phi=x[:NG].tolist(), eligible=True)
            if keep is None and l == nr - 1 and ext < EXT_MAX:          # Stage 8d2 (user decision 16 Nov): no eligible set after the last planned round = fly one more round (theta tuned after this round), up to 2
                nr += 1; ext += 1; r['extension_round_added'] = ext
            if RESTART_BEST:          # Stage 8e rule RS 1b: R3 in this round and in the previous one, theta_best exists -> no further tuning, result = theta_best, no new gain set is flown
                r['restart_from_best'] = False; r['prev_r3'] = prev_r3
                if r3 and prev_r3 and keep is not None: rs_stop = True; r['rs_stop'] = 'two R3 rounds in a row'; rec['rs_stop'] = 'two R3 rounds in a row'; rec['halt'] = 'two R3 rounds in a row'
                prev_r3 = bool(r3)
        elif keep is None or rc['cost'] <= keep['cost']:
            keep = dict(cost=rc['cost'], round=l, phi=x[:NG].tolist())
        log('[%s %s lr %g] round %d  real 3-D RMS %.2f cm  z %.2f cm  crashes %d  psi err %s' % (plant['variant'], method, lr, l, rc['rms3d_cm'], rc['z_rms_cm'], rc['crashed'], np.round(x[NG:] - PSI_TRUE, 3).tolist()))
        if STRICT: fl = [u if u is not None else f for u, f in zip(used, fl)]          # Stage 8d: below, only the usable flights are fitted (scen_idx); fl[i] is the flight whose trace is used
        traces = {i: [f['trace'] if trace_fn is None else trace_fn(f['trace'], l, i)] for i, f in enumerate(fl)}      # Stage 4e: trace_fn = measured-gyro variants of the fit target (default: the state trace as it is)
        t1 = time.time()
        if method == 'cotune' and l < nr and not (skip_last_fit and l == nr - 1) and not (STRICT and all(u is None for u in used)) and not rs_stop:   # Stage 8d: no usable flight at all in strict mode = no fit   # skip_last_fit: theta_6 is never flown, so the fit of the last round is unused (default off)
            if STRICT:          # Stage 8d: fit on the usable flights only (equal weights over them); the scenario list is the subset, the traces are re-indexed
                sub = [i for i, u in enumerate(used) if u is not None]
                if FIT_RULE_A4:          # Stage F2h
                    sub, dec = pool.fit_rule_a4(x, sub); r['fit_rule_a4'] = dec
                    if dec['a4_in_fit']: log('    F2h fit: A4 %s (model A4 max tilt %.1f deg)' % ('excluded' if dec['excluded'] else 'included', dec['a4_max_tilt']))
                    else: log('    F2h fit: A4 not in the fit set (no usable A4 flight)')
                tr_sub = {j: traces[i] for j, i in enumerate(sub)}
                fit_fn = lambda xx: pool.rollouts('sysid', xx, tr_sub, scen_list=[TUNING[i] for i in sub])
            else:
                fit_fn = lambda xx: pool.rollouts('sysid', xx, traces)
            cf = (lambda xx, ii: fd_check(pool, 'sysid', xx, ii, traces)) if l in checks_rounds else None
            _n0 = len(getattr(pool, 'drop_log', []))
            x, rf = adam_inner(fit_fn, x, psi_idx, lr, checks=set(check_epochs) if cf else None, check_fn=cf, label='fit beta, round %d' % l, stop=stop, best=best, paper_stop=paper_stop)
            r['fit'] = rf; r['seconds_fit'] = time.time() - t1
            if MODEL_CRASH_GUARD: r['guard_fit'] = guard_summary(pool.drop_log[_n0:]); log('    guard fit: %s' % json.dumps(r['guard_fit'], default=str))
            log('    fit: %d epochs, %s, Jn at the last epoch %.3f, at the best iterate %s, psi err %s (%.0f s)' % (rf['epochs'], rf['reason'], rf['log'][-1]['Jn'], _jn_best(rf), np.round(x[NG:] - PSI_TRUE, 3).tolist(), r['seconds_fit']))
        r['psi_after_fit'] = x[NG:].tolist()
        t2 = time.time()
        if (l < nr - 1 or (extra_final_flight and l < nr)) and not rs_stop:
            pool.noise_seeds = tuple(noise_seeds_of(l)) if noise_seeds_of else None      # Stage 3d variant A: fixed noise seeds of this round's tuning step
            r['noise_seeds'] = pool.noise_seeds
            if RESTART_BEST and r3 and keep is not None:          # Stage 8e rule RS 1a: the tuning step of an R3 round starts from theta_best (the +-25 % box is around theta_best); the beta fit above is unchanged
                x = np.array(x, float); x[:NG] = np.array(keep['phi']); r['restart_from_best'] = True; r['restart_theta_best_round'] = keep['round']
            tune_fn = lambda xx: pool.rollouts('task', xx, None)
            _mon = {'seeds': list(pool.noise_seeds or []), 'before': pool.noisy_cells_J(x)} if RULE_B_CELLS else None          # Stage F2g monitoring: noisy cost of the rule-B cells at the gains the tuning step starts from
            _n0 = len(getattr(pool, 'drop_log', []))
            x, rt = adam_inner(tune_fn, x, phi_idx, lr, label='tune theta, round %d' % l, stop=stop, best=best, limit=None if not gain_limit else float(np.log(1 + gain_limit)), paper_stop=paper_stop)
            r['tune'] = rt; r['seconds_tune'] = time.time() - t2
            if _mon is not None:          # Stage F2g monitoring: after the step (same seeds) and at fixed seeds 6000/6001 (comparable across rounds)
                _mon['after'] = pool.noisy_cells_J(x); _mon['after_fixed_6000_6001'] = pool.noisy_cells_J(x, (6000, 6001)); r['ruleB_noisy_J'] = _mon
                log('    rule B monitoring (noisy J of %s, value only): before %s after %s after@fixed seeds %s' % (list(RULE_B_CELLS), _mon['before'], _mon['after'], _mon['after_fixed_6000_6001']))
            if MODEL_CRASH_GUARD: r['guard_tune'] = guard_summary(pool.drop_log[_n0:]); log('    guard tune: %s' % json.dumps(r['guard_tune'], default=str))
            log('    tune: %d epochs, %s, Jn at the last epoch %.3f, at the best iterate %s (%.0f s)' % (rt['epochs'], rt['reason'], rt['log'][-1]['Jn'], _jn_best(rt), r['seconds_tune']))
        r['seconds_round'] = time.time() - t0
        rec['rounds'].append(r)
        if RESUME_STATE: _save_resume_state(RESUME_STATE, rec, x, keep, prev_r3, rs_stop, nr, ext, l, _fp)          # Stage F2k
        if on_round:
            on_round(rec)          # Stage 3d: partial record saved after every round
        if rs_stop: break          # Stage 8e rule RS 1b
        if stop_after is not None and stop_after(rec):      # Stage 4e: early stop of the loop after this round (the record keeps the rounds done)
            break
    if STRICT:
        rec['strict'] = True
        rec['extension_rounds_used'] = ext
        if keep is None: keep = dict(cost=None, round=None, phi=None, eligible=False, note='no eligible set after extension: ask the user' if ext >= EXT_MAX else 'no eligible set (loop stopped early): ask the user')          # never theta_0 as a silent fallback
        elif ext: log('extension rounds used: %d' % ext)
    rec['best'] = keep
    return rec


def evaluate(pool, phi, plant, seeds=(1000, 1001, 1002, 1003, 1004), scen_list=None):
    """Final evaluation of a gain set on the real drone: 5 noise seeds on every tuning and test cell (no repeat of crashed flights).
    Returns list of dict(scenario, role, seed, rms3d_cm, z_rms_cm, crashed)."""
    from frsim.scenarios import tuning_cells  # noqa: F401
    cells = [(s, c, 'tuning') for s, c in TUNING] + [(s, c, 'test') for s, c in TEST] if scen_list is None else scen_list
    gains = gains_of(phi)
    jobs = [(s, c, gains, plant, seed) for s, c, _ in cells for seed in seeds]
    res = pool.fly(jobs); out = []
    for (s, c, seed_), (tr, stable, tilt) in zip([(s, c, sd) for s, c, _ in cells for sd in seeds], res):
        role = [r for ss, cc, r in cells if ss == s and cc == c][0]
        cst, cz = flight_cost(tr, R.build(s, c).scenario_s)
        out.append(dict(scenario=s, cell=c, role=role, seed=seed_, rms3d_cm=100 * cst ** 0.5, z_rms_cm=100 * cz ** 0.5, crashed=not stable, floor=floor_failed(tr, R.build(s, c).scenario_s), tilt=tilt))
    return out


def jdump(obj, path):
    def conv(o):
        if isinstance(o, np.ndarray):
            return o.tolist()
        if isinstance(o, (np.floating, np.integer)):
            return o.item()
        raise TypeError(type(o))
    json.dump(obj, open(path, 'w'), indent=1, default=conv)


def strip_traces(rec):
    """Copy of a record without large arrays (none are stored in rec; flights' traces stay in memory only)."""
    return rec


def worker_parts(args):
    """(scenario, cell, x (14,), trace) -> J_sysId and its four parts (p, v, q, w) at x (forward only), for the diagnostics."""
    scen, cell, x, tr = args
    import torch
    import costs as C
    import ingest
    S = model()
    ref = R.build(scen, cell)
    z = torch.tensor(np.asarray(x)[None], dtype=torch.float64)
    with torch.no_grad():
        out = S.rollout(ref, z[:, :NG], z[:, NG:], compile=True)
        J, parts = C.j_sysid(out, ingest.on_grid(ingest.from_trace(tr), out['t']), ref.scenario_s, parts=True)
    return float(J), {k: float(v) for k, v in parts.items()}


def worker_flyclean(args):
    """Like worker_fly with the sensor noise switched off (diagnostics)."""
    scen, cell, gains, plant, seed = args
    from frsim.episode import EpisodeConfig, run_episode
    p = config.plant_with(plant['overrides'])
    r = run_episode(EpisodeConfig(CTRL, scen, cell, gains, plant['variant'], seed, plant=p, noise=False, record_state=True))
    return r.state_trace, bool(r.stable), float(r.tilt_max_deg)
