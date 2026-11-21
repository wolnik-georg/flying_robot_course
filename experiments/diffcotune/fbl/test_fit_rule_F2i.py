# Stage F2i unit test: DIFFCOTUNE_FIT_RULE_A4=always excludes A4 in every round. Log dryrun/fbl/logs/f2i/test_fit_rule_always.log
import os, sys, json, time
os.environ.update(DIFFCOTUNE_CONTROLLER='FBL', DIFFCOTUNE_METHOD='ours', DIFFCOTUNE_GRAD_MODE='cfwd', DIFFCOTUNE_FBL_VARIANT='both', FRSIM_FBL_VARIANT='both', OMP_NUM_THREADS='2', TORCHINDUCTOR_COMPILE_THREADS='1', CUDA_VISIBLE_DEVICES='-1', DIFFCOTUNE_POOL='3', DIFFCOTUNE_MODEL_CRASH_GUARD='1', DIFFCOTUNE_FIT_RULE_A4='always')
D = '/home/georg/Desktop/flying_robot_course_fbl/experiments/diffcotune'
for p in (D + '/fbl', D, D + '/dryrun'): sys.path.insert(0, p)
import numpy as np, subprocess
import loop_lib as L
from frsim import config
from frsim.episode import EpisodeConfig, run_episode
NG = L.NG; M = L.METHOD_SETTINGS['ours']; TUN = L.TUNING
def say(*a): print(time.strftime('%H:%M:%S'), *a, flush=True)
def main():
    ok = []
    def chk(name, c, extra=''): ok.append(bool(c)); say(('PASS ' if c else 'FAIL ') + name, extra)
    chk('mode always in this process', L.FIT_RULE_A4_MODE == 'always' and L.FIT_RULE_A4)
    fe = json.load(open(D + '/dryrun/fbl/logs/f2h/fit_experiment.json')); f2 = np.array(fe['variants']['F2']['beta'])
    P1 = L.PLANTS['P1']; p1 = config.plant_with(P1['overrides']); g0 = L.gains_of(np.zeros(NG)); traces = {}
    for i, (s, c) in enumerate(TUN): traces[i] = [run_episode(EpisodeConfig('FBL', s, c, g0, P1['variant'], 100 + i, plant=p1, noise=True, record_state=True)).state_trace]
    pool = L.Pool(len(TUN), states=M['states']); allidx = [0, 1, 2, 3, 4]
    try:
        for nm, x in (('G0 beta 0', np.zeros(NG + L.N_BETA)), ('G0 F2 beta (model A4 does not crash)', np.r_[np.zeros(NG), f2])):
            sub, dec = pool.fit_rule_a4(x, allidx); say(nm, dec)
            chk('A4 excluded, all rounds: ' + nm, dec['excluded'] and sub == [0, 1, 2, 3] and dec['mode'] == 'always')
        chk('no-crash case really has no crash', not dec['a4_crash'], 'tilt %.1f' % dec['a4_max_tilt'])
        xf = np.r_[np.zeros(NG), f2]; sub, _ = pool.fit_rule_a4(xf, allidx); tr_sub = {j: traces[i] for j, i in enumerate(sub)}
        xa, _ = L.adam_inner(lambda xx: pool.rollouts('sysid', xx, tr_sub, scen_list=[TUN[i] for i in sub]), xf.copy(), L.PSI_FIT_IDX, M['lr'], K2=3, label='3ep with rule always', stop=False, best=M['best'])
        xb, _ = L.adam_inner(lambda xx: pool.rollouts('sysid', xx, {j: traces[i] for j, i in enumerate([0, 1, 2, 3])}, scen_list=[TUN[i] for i in [0, 1, 2, 3]]), xf.copy(), L.PSI_FIT_IDX, M['lr'], K2=3, label='3ep 4 cells explicit', stop=False, best=M['best'])
        chk('fit = the 4-cell (F2) fit', float(np.abs(xa - xb).max()) == 0.0)
        sub3, dec3 = pool.fit_rule_a4(xf, [0, 1, 2, 3]); chk('no A4 in the fit set: no-op', sub3 == [0, 1, 2, 3] and not dec3['a4_in_fit'])
    finally: pool.close()
    r = subprocess.run([sys.executable, '-c', "import os,sys;os.environ.update(DIFFCOTUNE_CONTROLLER='FBL',DIFFCOTUNE_GRAD_MODE='cfwd',DIFFCOTUNE_FIT_RULE_A4='bogus');sys.path[:0]=['%s/fbl','%s','%s/dryrun'];import loop_lib" % (D, D, D)], capture_output=True, text=True)
    chk('invalid value rejected', r.returncode != 0 and 'bogus' in r.stderr)
    r = subprocess.run([sys.executable, '-c', "import os,sys;os.environ.update(DIFFCOTUNE_CONTROLLER='FBL',DIFFCOTUNE_GRAD_MODE='cfwd');os.environ.pop('DIFFCOTUNE_FIT_RULE_A4',None);sys.path[:0]=['%s/fbl','%s','%s/dryrun'];import loop_lib as L;print(L.FIT_RULE_A4, L.FIT_RULE_A4_MODE)" % (D, D, D)], capture_output=True, text=True)
    chk('default OFF', r.stdout.strip().endswith('False 0'), r.stdout.strip()[-20:])
    say('ALL PASS' if all(ok) else 'SOME FAIL', '%d/%d' % (sum(ok), len(ok))); sys.exit(0 if all(ok) else 1)
if __name__ == '__main__': main()
