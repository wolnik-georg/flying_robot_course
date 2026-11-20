# Stage F2h unit test c (env set before import; spawn pool needs the main guard). Logs to dryrun/fbl/logs/f2h/test_c_fit_rule.log
import os, sys, json, time
os.environ.update(DIFFCOTUNE_CONTROLLER='FBL', DIFFCOTUNE_METHOD='ours', DIFFCOTUNE_GRAD_MODE='cfwd', DIFFCOTUNE_FBL_VARIANT='both', FRSIM_FBL_VARIANT='both', OMP_NUM_THREADS='2', TORCHINDUCTOR_COMPILE_THREADS='1', CUDA_VISIBLE_DEVICES='-1', DIFFCOTUNE_POOL='3', DIFFCOTUNE_MODEL_CRASH_GUARD='1', DIFFCOTUNE_FIT_RULE_A4='1')
D = '/home/georg/Desktop/flying_robot_course_fbl/experiments/diffcotune'
for p in (D + '/fbl', D, D + '/dryrun'): sys.path.insert(0, p)
import numpy as np
import loop_lib as L, reference as R
from frsim import config
from frsim.episode import EpisodeConfig, run_episode
NG = L.NG; M = L.METHOD_SETTINGS['ours']; TUN = L.TUNING
def say(*a): print(time.strftime('%H:%M:%S'), *a, flush=True)
def main():
    ok = []
    def chk(name, c, extra=''): ok.append(bool(c)); say(('PASS ' if c else 'FAIL ') + name, extra)
    chk('flag ON in this process', L.FIT_RULE_A4 is True)
    fe = json.load(open(D + '/dryrun/fbl/logs/f2h/fit_experiment.json')); f2 = np.array(fe['variants']['F2']['beta'])
    P1 = L.PLANTS['P1']; p1 = config.plant_with(P1['overrides']); g0 = L.gains_of(np.zeros(NG)); traces = {}
    for i, (s, c) in enumerate(TUN): traces[i] = [run_episode(EpisodeConfig('FBL', s, c, g0, P1['variant'], 100 + i, plant=p1, noise=True, record_state=True)).state_trace]
    pool = L.Pool(len(TUN), states=M['states']); x0 = np.zeros(NG + L.N_BETA); allidx = [0, 1, 2, 3, 4]
    try:
        # 1 crash case: round-0 start (G0, beta 0): A4 crashes in the model -> A4 excluded; the fit equals the F2 fit of c9061854 (diff 0.0)
        sub, dec = pool.fit_rule_a4(x0, allidx); say('decision at G0, beta 0:', dec)
        chk('crash: A4 excluded', dec['excluded'] and dec['a4_crash'] and sub == [0, 1, 2, 3] and dec['a4_max_tilt'] >= 45, 'tilt %.1f' % dec['a4_max_tilt'])
        tr_sub = {j: traces[i] for j, i in enumerate(sub)}
        x, rf = L.adam_inner(lambda xx: pool.rollouts('sysid', xx, tr_sub, scen_list=[TUN[i] for i in sub]), x0.copy(), L.PSI_FIT_IDX, M['lr'], label='F2h crash case', stop=False, best=M['best'], paper_stop=M['paper_stop'])
        d = float(np.abs(x[NG:] - f2).max()); chk('crash: fitted beta == F2 beta of c9061854', d == 0.0, 'max abs diff %g' % d)
        # 2 no-crash case: at the F2 beta (model A4 13.3 deg at G0) A4 stays; the returned set is the input set, and a 3-epoch fit through the rule equals the same fit without the rule
        xf = np.r_[np.zeros(NG), f2]; sub2, dec2 = pool.fit_rule_a4(xf, allidx); say('decision at G0, F2 beta:', dec2)
        chk('no crash: A4 kept', (not dec2['excluded']) and sub2 == allidx and dec2['a4_max_tilt'] < 45, 'tilt %.1f' % dec2['a4_max_tilt'])
        n0 = len(pool.drop_log)
        xa, _ = L.adam_inner(lambda xx: pool.rollouts('sysid', xx, traces, scen_list=[TUN[i] for i in sub2]), xf.copy(), L.PSI_FIT_IDX, M['lr'], K2=3, label='3ep with rule', stop=False, best=M['best'])
        xb, _ = L.adam_inner(lambda xx: pool.rollouts('sysid', xx, traces), xf.copy(), L.PSI_FIT_IDX, M['lr'], K2=3, label='3ep current code', stop=False, best=M['best'])
        d2 = float(np.abs(xa - xb).max()); chk('no crash: identical to current code (3 epochs)', d2 == 0.0, 'max abs diff %g' % d2)
        # 3 no A4 usable flight: rule is a no-op
        sub3, dec3 = pool.fit_rule_a4(x0, [0, 1, 2, 3]); chk('no A4 in fit set: no-op', sub3 == [0, 1, 2, 3] and not dec3['a4_in_fit'])
    finally: pool.close()
    # 4 flag OFF in a fresh process: attribute False and the run_loop fit path does not call the rule (source check + env)
    import subprocess
    r = subprocess.run([sys.executable, '-c', "import os,sys;os.environ.update(DIFFCOTUNE_CONTROLLER='FBL',DIFFCOTUNE_GRAD_MODE='cfwd');os.environ.pop('DIFFCOTUNE_FIT_RULE_A4',None);sys.path[:0]=['%s/fbl','%s','%s/dryrun'];import loop_lib as L;print(L.FIT_RULE_A4)" % (D, D, D)], capture_output=True, text=True)
    chk('flag OFF by default', r.stdout.strip().endswith('False'), r.stdout.strip()[-20:])
    say('ALL PASS' if all(ok) else 'SOME FAIL', '%d/%d' % (sum(ok), len(ok))); sys.exit(0 if all(ok) else 1)
if __name__ == '__main__': main()
