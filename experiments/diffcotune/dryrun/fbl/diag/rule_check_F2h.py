# F2h read-only: frsim A1 (P1) cost at each round's start gains: noise-free, and noisy seeds 6000/6001 (mean), to apply the F2h stop rules.
import os, sys, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fitexp_lib as X
import numpy as np, loop_lib as L, reference as R
from frsim import config
from frsim.episode import EpisodeConfig, run_episode
def main():
    d = json.load(open(X.D + '/dryrun/stage8/results/loop_FBL_FBLboth_ours_strict.json')); P1 = L.PLANTS['P1']; p1 = config.plant_with(P1['overrides']); s, c = L.TUNING[0]; S = R.build(s, c).scenario_s; out = []
    for r in d['rounds']:
        g = L.gains_of(np.array(r['phi'])); J = lambda seed, noise: L.flight_cost(run_episode(EpisodeConfig('FBL', s, c, g, P1['variant'], seed, plant=p1, noise=noise, record_state=True)).state_trace, S)[0]
        o = dict(round=r['round'], noisefree=J(0, False), noisy_6000_6001=float(np.mean([J(6000, True), J(6001, True)])), real_A1=r['flights'][0]['cost']); out.append(o); print(o, flush=True)
    json.dump(out, open(X.D + '/dryrun/fbl/logs/f2h/rule_check.json', 'w'), indent=1)
if __name__ == '__main__': main()
