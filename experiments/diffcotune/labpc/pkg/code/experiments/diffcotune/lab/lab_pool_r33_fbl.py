"""F4 step 3 (opt-in, DIFFCOTUNE_PLANT=r33, FBL only; the S0-S3 file of the audit is lab_pool_r33.py, this one has another name on purpose): the lab round of FBL on the KD tuning model (fbl_model_r33) with the interface
round.py uses from lab_pool.PoolTop (rollouts, tops, noise_seeds, pool.map for the safety preview, close), plus the per-scenario supply voltage (--flight-voltage), the oscillation detector on an ingested flight
(--osc-restart; the detector and thresholds are copied from desk_s1_gap/hold_out.py of the audit: 2-6 Hz band, 13.5 deg and 262 deg/s) and the frsim plant of a fitted beta for the preview.
Gradient: reverse mode through the model (as the audit's S1 / S3 rounds on KD, --grad-mode reverse); the compiled forward sensitivity of fsens_fbl.py exists only for the old model."""
import dataclasses, json, os, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE.parent / 'dryrun')); sys.path.insert(0, str(HERE))
import loop_lib as L  # noqa
import reference as R  # noqa
import lab_pool as LP  # noqa
OSC_ATT_DEG, OSC_RATE_DPS = 13.5, 262.0
if os.environ.get('F4_SIM'):          # spawned workers inherit sys.path: the patched frsim stays first
    while os.environ['F4_SIM'] in sys.path: sys.path.remove(os.environ['F4_SIM'])
    sys.path.insert(0, os.environ['F4_SIM'])


def worker_rollout_r33(args):
    kind, scen, cell, x, traces, states, noise_seeds, top, volt = args
    import torch
    import costs as C, ingest
    S = L.model()
    ref = R.build(scen, cell)
    if top is not None: ref = dataclasses.replace(ref, top_pos=top[0], top_vel=top[1])
    z = torch.tensor(np.asarray(x)[None], dtype=torch.float64, requires_grad=True); NG = L.NG
    with torch.set_grad_enabled(True):
        if kind.startswith('task') and noise_seeds:
            nz = [S.frsim_noise(sd, ref.n_ticks, bool(ref.has_top)) for sd in noise_seeds]; n = len(nz)
            out = S.rollout(ref, z[:, :NG].expand(n, NG), z[:, NG:].expand(n, z.shape[1] - NG), compile=True, noise=nz, volt=volt)
            Js = [C.j_task(out, ref.scenario_s).mean()]
        elif kind.startswith('task'):
            out = S.rollout(ref, z[:, :NG], z[:, NG:], compile=True, volt=volt); Js = [C.j_task(out, ref.scenario_s).sum()]
        else:
            out = S.rollout(ref, z[:, :NG], z[:, NG:], compile=True, volt=volt)
            Js = [C.j_sysid(out, ingest.on_grid(ingest.from_trace(tr), out['t']), ref.scenario_s, states=states).sum() / len(traces) for tr in traces]
    J = sum(Js)
    for i, Ji in enumerate(Js): Ji.backward(retain_graph=i < len(Js) - 1)
    return float(J), z.grad[0].numpy().copy()


class PoolR33(LP.PoolTop):
    def __init__(self, n=None, states=L.ALL_STATES, noise_seeds=None, tops=None, volts=None):
        super().__init__(n, states, noise_seeds, tops); self.volts = volts or {}          # {index in the scenario list: supply voltage of the model row} (--flight-voltage); None = KD battery voltage

    def rollouts(self, kind, x, traces_by_scen, scen_list=L.TUNING):
        res = self.pool.map(worker_rollout_r33, [(kind, s, c, x, traces_by_scen.get(i) if traces_by_scen else None, self.states, self.noise_seeds, self.tops.get(i), self.volts.get(i)) for i, (s, c) in enumerate(scen_list)], chunksize=1)
        J = float(np.mean([r[0] for r in res])); g = None if res[0][1] is None else np.mean([r[1] for r in res], axis=0)
        return J, g


def fitted_plant(psi, volt=None):
    import fbl_model  # noqa  (first: its DIFFCOTUNE_PLANT=r33 hook imports fbl_model_r33)
    import fbl_model_r33 as M
    return dict(overrides=M.fitted_plant33(psi, volt), variant='nominal')


def flight_voltage(csv_path, scenario_s):
    """mean logged battery voltage (cf5 vbat) of a merged uSD flight over the scenario part."""
    import pandas as pd
    d = pd.read_csv(csv_path, comment='#'); c = [k for k in d.columns if k.startswith('cf5') and k.endswith('.vbat')]
    v = d.loc[(d.t > 0) & (d.t <= scenario_s), c[0]].to_numpy(float); v = v[np.isfinite(v)]
    return float(v.mean())


def _eul(qx, qy, qz, qw):
    from scipy.spatial.transform import Rotation
    e = Rotation.from_quat(np.stack([qx, qy, qz, qw], 1)).as_euler('xyz', degrees=True); return e[:, 0], e[:, 1]


def _detector(t, rx, ry, rate_x, rate_y, sc_s):
    """copy of desk_s1_gap/hold_out.detector: 2-6 Hz, max over 2 s windows."""
    m = (t > 0) & (t <= sc_s); t = t[m]
    tu = np.arange(t[0], t[-1], 0.01); out = {}
    for key, (a, b) in (('att_deg', (rx, ry)), ('rate_dps', (rate_x, rate_y))):
        sig = []
        for v in (a, b):
            v = np.interp(tu, t, v[m]); v = v - v.mean()
            Fq = np.fft.rfft(v); fr = np.fft.rfftfreq(len(v), 0.01); Fq[(fr < 2) | (fr > 6)] = 0
            sig.append(np.fft.irfft(Fq, len(v)))
        p = sig[0] ** 2 + sig[1] ** 2; w = min(200, len(p))
        cs = np.concatenate([[0], np.cumsum(p)]); win = (cs[w:] - cs[:-w]) / w
        out['det_' + key] = float(np.sqrt(win.max()))
    return out


def osc_detect(trace, scenario_s):
    """Oscillation detector on an ingested state trace (t, p, v, q xyzw, w rad/s): 2-6 Hz band of roll / pitch (deg) and of the body rates (deg/s), largest 2 s RMS -> dict(att_deg, rate_dps, flagged)."""
    tr = np.asarray(trace, float); rx, ry = _eul(tr[:, 7], tr[:, 8], tr[:, 9], tr[:, 10]); d = _detector(tr[:, 0], rx, ry, np.degrees(tr[:, 11]), np.degrees(tr[:, 12]), scenario_s)
    return dict(att_deg=float(d['det_att_deg']), rate_dps=float(d['det_rate_dps']), flagged=bool(d['det_att_deg'] >= OSC_ATT_DEG and d['det_rate_dps'] >= OSC_RATE_DPS))


def start_values():
    import fbl_model  # noqa  (first: its DIFFCOTUNE_PLANT=r33 hook imports fbl_model_r33)
    import fbl_model_r33 as M
    return [float(v) for v in M.BETA_START33]
