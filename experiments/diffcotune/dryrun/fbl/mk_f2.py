#!/usr/bin/env python3
"""Stage F2.6: write the job files of the FBL queue (dryrun/fbl/jobs_<name>.json, for dryrun/stage3c/job_runner.py) in the order of f2.sh. Every job runs in dryrun/stage8 (results there, with FBL tags),
logs in dryrun/fbl/logs/<name>.log / .rc / t_start_ / t_end_."""
import json, shlex, sys
from pathlib import Path
HERE = Path(__file__).resolve().parent; S8 = HERE.parent / 'stage8'; TOP = HERE.parents[1]
PY = '/usr/bin/python3'
ENV = 'DIFFCOTUNE_METHOD=ours DIFFCOTUNE_GRAD_MODE=cfwd OMP_NUM_THREADS=2 TORCHINDUCTOR_COMPILE_THREADS=1 DIFFCOTUNE_POOL=3 DIFFCOTUNE_MAXTASKS=20'          # F2j: 3 workers, recycled after 20 tasks (memory); no effect on results
OUT = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE          # optional: write the job files elsewhere (regeneration check); the commands inside still point to HERE
jobs = []
def job(name, ctrl, variant, procs, mem, cmd):
    flags = (' DIFFCOTUNE_FBL_VARIANT=%s DIFFCOTUNE_MODEL_CRASH_GUARD=1' % variant) if variant else ''          # F2f: the model crash guard in every FBL job
    if variant == 'both': flags += ' DIFFCOTUNE_FIT_RULE_A4=always'          # F2i: A4 out of the fit in every round (F2h per-round rule = value 1), the four *_both jobs
    if variant == 'both': flags += ' DIFFCOTUNE_NOISEFREE_TASK_CELLS=A1'          # F2g rule B: exactly the four *_both jobs (gateF, dryF, rtestF, gate9F)
    env = 'export DIFFCOTUNE_CONTROLLER=%s %s%s; ' % (ctrl, ENV, flags)
    sh = env + 'cd %s && date +%%T > %s/logs/t_start_%s.txt && %s > %s/logs/%s.log 2>&1; echo $? > %s/logs/%s.rc; date +%%T > %s/logs/t_end_%s.txt' % (S8, HERE, name, cmd, HERE, name, HERE, name, HERE, name)
    (OUT / ('jobs_%s.json' % name)).write_text(json.dumps([dict(name=name, argv=['bash', '-c', sh], procs=procs, mem_gb=mem, log='logs/job_%s.log' % name)], indent=1)); jobs.append(name)
job('regressF2_S0', 'S0', None, 6, 10.0, '%s/regressF2.sh S0' % HERE)
job('regressF2_S2', 'S2', None, 6, 10.0, '%s/regressF2.sh S2' % HERE)
for v in ('base', 'rom', 'both'):
    tag = 'FBL' + v
    job('gateF_' + v, 'FBL', v, 2, 5.0, '%s %s/fbl/gate9F.py --tag %s --preset' % (PY, TOP, tag))
    job('dryF_' + v, 'FBL', v, 4, 13.0, 'env DIFFCOTUNE_POOL=3 DIFFCOTUNE_DRY_STRICT=1 DIFFCOTUNE_RESTART_BEST=1 %s run_8.py --tag %s_ours_strict --no-eval' % (PY, tag))
    job('rtestF_' + v, 'FBL', v, 4, 13.0, 'env DIFFCOTUNE_POOL=3 %s %s/lab/dry_test5_fbl.py --controller FBL --variant %s --strict-dry' % (PY, TOP, v))
    job('gate9F_' + v, 'FBL', v, 2, 5.0, '%s %s/fbl/gate9F.py --tag %s --loop results/loop_FBL_%s_ours_strict.json' % (PY, TOP, tag, tag))
(OUT / 'f2_jobs.txt').write_text('\n'.join(jobs) + '\n'); print(jobs)
