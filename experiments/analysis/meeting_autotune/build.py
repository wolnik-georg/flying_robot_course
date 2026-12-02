#!/usr/bin/env python3
"""One command for every number and plot of docs/meetings/DRAFT_autotuning.md and DRAFT_autotuning_backup.md.

  ~/.pyenv/versions/flying_robots/bin/python experiments/analysis/meeting_autotune/build.py            # build
  ~/.pyenv/versions/flying_robots/bin/python experiments/analysis/meeting_autotune/build.py --check    # build twice, compare the hashes

Steps (each a script in this folder, run in a fresh interpreter, 1 process, CPU only):
  s1_flights.py      merged uSD logs of all tuning rounds -> cost per flight, compared with the value stored by round.py   -> out/flights.json
  s2_ladder_raw.py   raw uSD: ladder 30 Nov, round 5 of 22 Nov, gains logged on 28 Nov, 2-6 Hz detector on the real flights -> out/raw_checks.json
  s3_analysis.py     tables, statistics (bootstrap seed fixed), plots                                                       -> out/numbers.json, out/tables.md, assets
  s4_backup.py       docs/meetings/DRAFT_autotuning_backup.md from ledger.md, the tables and the sha256 lists
Not rerun here: s0_replay_kd.py (the one small replay in the frozen simulator, 3 episodes; its result out/replay_kd.npz is an input with a sha256).
Reads the main folder, the audit worktree and nothing else; writes only inside this worktree. Prints the sha256 of every output."""
import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
WT = HERE.parents[2]
PY = sys.executable
ASSETS = WT / 'docs/meetings/assets/DRAFT_autotuning'


def sha(p):
    return hashlib.sha256(open(p, 'rb').read()).hexdigest()


def run_once():
    env = dict(os.environ, CUDA_VISIBLE_DEVICES='-1', PYTHONDONTWRITEBYTECODE='1', PYTHONHASHSEED='0', OMP_NUM_THREADS='1')
    for s in ('s1_flights.py', 's2_ladder_raw.py', 's3_analysis.py', 's4_backup.py'):
        r = subprocess.run([PY, str(HERE / s)], cwd=HERE, env=env, capture_output=True, text=True)
        (HERE / 'out').mkdir(exist_ok=True)
        open(HERE / 'out' / (s[:-3] + '.log'), 'w').write('\n'.join(l for l in (r.stdout + r.stderr).splitlines() if 'Warning' not in l and 'warn' not in l and 'CUDA' not in l) + '\n')
        if r.returncode:
            print(r.stderr[-3000:]); sys.exit('step %s failed' % s)
    outs = [HERE / 'out' / n for n in ('flights.json', 'raw_checks.json', 'numbers.json', 'tables.md')] + sorted(ASSETS.glob('*.png')) + [WT / 'docs/meetings/DRAFT_autotuning_backup.md']
    return {str(p.relative_to(WT)): sha(p) for p in outs}


if __name__ == '__main__':
    a = run_once()
    if '--check' in sys.argv:
        b = run_once(); diff = [k for k in a if a[k] != b.get(k)]
        print('second run: %d outputs, %d differ %s' % (len(b), len(diff), diff))
    json.dump(a, open(HERE / 'out/output_sha256.json', 'w'), indent=1, sort_keys=True)
    for k, v in sorted(a.items()):
        print(v, k)
