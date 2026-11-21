# F2h read-only: model A8 (noise-free) tilt/onset at each round's start gains and beta (loop psi before fit, psi after fit, true P1 beta), old A8 cell (8 s, 2 passes) vs the new lab cell (6 s, 4 passes).
import os, sys, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fitexp_lib as X
import numpy as np, torch, loop_lib as L, fbl_model as FM, reference as R
NG = L.NG
def main():
    d = json.load(open(X.D + '/dryrun/stage8/results/loop_FBL_FBLboth_ours_strict.json'))
    cells = dict(old=dict(dz=0.375, span=1.0, duration=8.0, settle=2.0, passes=2), new=dict(dz=0.375, span=1.0, duration=6.0, settle=2.0, passes=4)); out = []
    def run(cell, phi, psi):
        ref = R.build('A8', cell); S = ref.scenario_s
        with torch.no_grad(): o = FM.rollout(ref, np.asarray(phi, float)[None], np.asarray(psi, float)[None], compile=True)
        t = np.asarray(o['t']); tilt = FM.tilt_deg(o['q'][:, 0]).numpy(); w = (t > 0) & (t <= S); hit = np.where(tilt[w] >= FM.TILT_CRASH_DEG)[0]
        return dict(scenario_s=S, max_tilt=float(tilt[w].max()), crash=bool(len(hit)), onset=float(t[w][hit[0]]) if len(hit) else None)
    for r in d['rounds']:
        for nm, psi in (('psi_start', r['psi']), ('psi_after_fit', r['psi_after_fit']), ('psi_true', L.PSI_TRUE)):
            for cn, cell in cells.items():
                o = dict(round=r['round'], beta=nm, cell=cn, **run(cell, r['phi'], psi)); out.append(o); print(o, flush=True)
    json.dump(out, open(X.D + '/dryrun/fbl/logs/f2h/a8_model.json', 'w'), indent=1)
if __name__ == '__main__': main()
