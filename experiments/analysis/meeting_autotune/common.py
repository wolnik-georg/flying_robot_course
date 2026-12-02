"""Shared paths, style and the flight table for the auto-tuning meeting doc (docs/meetings/2026-12-03.md).

Data and the lab pipeline are READ from the main folder (the uSD logs, the simulator package and the round states are not in git);
everything this package writes goes into the worktree it lives in.

Decode / alignment: the lab's own tools only (experiments/diffcotune/usd_ingest.py: load_merged, estimate_frame, apply_frame; reference.build with the
flown TUNING cell, never cell=None). The cost is recomputed here with separate arithmetic (own_cost) and compared with the value stored by round.py.
"""
import hashlib
import json
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
WT = HERE.parents[2]                                             # this worktree (outputs)
MAIN = Path(os.environ.get('FRC_MAIN', Path.home() / 'Desktop/flying_robot_course'))   # read only
AUDIT = Path(os.environ.get('FRC_AUDIT', Path.home() / 'Desktop/frc_desk_audit'))      # read only
S1GAP = Path(os.environ.get('FRC_S1GAP', Path.home() / 'Desktop/frc_desk_s1gap'))      # read only
LAB = MAIN / 'experiments/diffcotune/lab'
MERGED = MAIN / 'experiments/logs/usd_merged'
RAW = MAIN / 'experiments/logs/usd_raw'
OUT = HERE / 'out'
ASSETS = WT / 'docs/meetings/assets/2026-12-03'

os.environ.setdefault('CUDA_VISIBLE_DEVICES', '-1')
os.environ['DIFFCOTUNE_METHOD'] = 'ours21'                       # so that usd_ingest also returns the stored position + attitude parts
sys.path.insert(0, str(MAIN / 'experiments/diffcotune'))

C = {'S0': '#2a6fdb', 'S1': '#d9480f', 'S2': '#0f9d76', 'S3': '#8e44c9'}      # as in docs/meetings/2026-11-26 (diffcotune_meeting_plots_v3.py)
NAME = {'S0': 'S0 geometric', 'S1': 'S1 INDI', 'S2': 'S2 geometric + NS2', 'S3': 'S3 INDI + NS2'}
CTRLS = ['S0', 'S1', 'S2', 'S3']
SCEN = ['A1', 'A8', 'A4', 'CIRCLE', 'FIG8']
TOP_FROM_LOG = ('A1', 'A8')                                      # lab/round.py
SEED = 20261202
NBOOT = 10000

# version -> (state root per controller, merged-log root for rounds >= 1); round 0 of every version = the same flights (rounds/<S>/round_0)
VERSIONS = {
    'v1': dict(state=lambda s: LAB / (s + '_v1'), logs='rounds', step='±25 %', cost='position'),
    'v2': dict(state=lambda s: LAB / 'v2' / s, logs='rounds_v2', step='±25 %', cost='position + attitude'),
    'v21': dict(state=lambda s: LAB / 'v21' / s, logs='rounds_v21', step='±10 %', cost='position + attitude'),
}


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def style():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size': 11, 'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True, 'grid.alpha': .3,
                         'savefig.dpi': 140, 'figure.dpi': 100, 'svg.hashsalt': 'meeting_autotune'})
    return plt


def save(fig, name):
    ASSETS.mkdir(parents=True, exist_ok=True)
    fig.savefig(ASSETS / name, bbox_inches='tight', metadata={'Software': None})
    import matplotlib.pyplot as plt
    plt.close(fig)


def log_folder(version, s, l):
    return MERGED / ('rounds' if l == 0 else VERSIONS[version]['logs']) / s / ('round_%d' % l)


def cell_of(scen):
    """The flown tuning cell (lab/round.py cell_of with role 'tuning', index 0): tuning_cells, except A4 = study cell 0."""
    from frsim.scenarios import study_cells, tuning_cells
    return (tuning_cells(scen) if scen != 'A4' else study_cells(scen))[0]


def _rot(q):
    """Rotation matrices of quaternions (n, 4) as x, y, z, w (own arithmetic, no library call)."""
    q = q / np.linalg.norm(q, axis=1, keepdims=True); x, y, z, w = q.T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], 1),
                     np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], 1),
                     np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], 1)], 1)


def own_cost(tr, ref):
    """Independent recomputation of the protocol v2.1 cost on the aligned trace (model frame):
    pos = mean ||p - p*||^2 [m^2] over 2 s < t <= scenario end, p* = model reference at the nearest 1 ms tick;
    att = mean tr(I - R*^T R)/2 with R from the logged quaternion and R* built here from the reference acceleration
    (z_b* along a* + g e_z, y_c = (0, 1, 0), as the controller); also the same position cost against the LOGGED command (frame-mapped)."""
    t = tr[:, 0]; m = (t > 2.0) & (t <= ref.scenario_s)
    idx = np.clip(np.rint((t[m] - ref.time_s[0]) / (ref.time_s[1] - ref.time_s[0])).astype(int), 0, len(ref.time_s) - 1)
    e = tr[m, 1:4] - ref.pos[idx]
    pos = float((e ** 2).sum(1).mean())
    F = ref.acc[idx] + np.array([0, 0, 9.81]); yc = np.array([0.0, 1.0, 0.0])
    n = lambda a: a / np.linalg.norm(a, axis=1, keepdims=True)
    xb = n(np.cross(np.broadcast_to(yc, F.shape), F)); yb = n(np.cross(F, xb)); zb = np.cross(xb, yb)
    Rs = np.stack([xb, yb, zb], 2); Rm = _rot(tr[m, 7:11])
    att = float(((3.0 - np.einsum('nij,nij->n', Rs, Rm)) / 2.0).mean())
    ec = tr[m, 1:4] - tr[m, 14:17]
    tilt = np.degrees(np.arccos(np.clip(Rm[:, 2, 2], -1, 1)))
    return dict(pos_m2=pos, att=att, cost=pos + att, rms3d_cm=100 * pos ** 0.5, att_deg=float(np.degrees(np.arccos(np.clip(1 - att, -1, 1)))),
                rms3d_cmd_cm=100 * float((ec ** 2).sum(1).mean()) ** 0.5, z_rms_cm=100 * float((e[:, 2] ** 2).mean()) ** 0.5,
                z_mean_cm=100 * float(e[:, 2].mean()), tilt_max_deg=float(tilt.max()), tilt_over25_s=float((tilt > 25).sum() * 0.002), n=int(m.sum()))


def ingest(path, scen, rotate_deg=None, lag_s=None):
    import usd_ingest as U
    return U.ingest_flight(path, scen, cell_of(scen), top_from_log=scen in TOP_FROM_LOG, rotate_deg=rotate_deg, lag_s=lag_s)


def boot_ci(x, stat=np.mean, n=NBOOT, seed=SEED):
    """Bootstrap 95 % interval of stat over the rows of x (resampled with replacement, fixed seed)."""
    x = np.asarray(x, float); rng = np.random.default_rng(seed)
    idx = rng.integers(0, len(x), (n, len(x)))
    v = np.array([stat(x[i]) for i in idx])
    return float(np.percentile(v, 2.5)), float(np.percentile(v, 97.5))


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def dump(obj, name):
    OUT.mkdir(parents=True, exist_ok=True)
    with open(OUT / name, 'w') as f:
        json.dump(obj, f, indent=1, sort_keys=True)
