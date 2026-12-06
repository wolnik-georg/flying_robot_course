#!/bin/bash
# cd 0.50 / new net: proofs after the change (one job, sequential). Run from fbl/cd050 after `. ../fbl_round_env.sh`.
DC=$(readlink -f ../..); LF=$DC/lab_fbl; Y=/tmp/claude-1000/f6/study_FBL_stock.yaml
mkdir -p /tmp/claude-1000/f6; git -C $HOME/Desktop/crazyswarm2 show study_FBL_stock:crazyflie/config/crazyflies.yaml > $Y
echo "== init"; for vd in "rom FBLrom_cd050" "both FBLboth_cd050_nnr01"; do set -- $vd; [ -e $LF/$2/round_0/state.json ] || python3 $LF/round.py --init --method ours21 --controller FBL --variant $1 --n-rounds 10 --state-dir $LF/$2 2>&1 | grep -v -i "warn\|cuda" | tail -1; done
echo "== preflight"; for v in base rom both; do /usr/bin/python3 $LF/preflight.py --controller FBL --variant $v --method ours21 --yaml $Y > preflight_$v.log 2>&1; echo "$v: $(tail -1 preflight_$v.log) | $(grep -c '^\[FAIL\]' preflight_$v.log) FAIL"; done
echo "== eq_check"; rm -rf /tmp/claude-1000/f6/frozen; mkdir -p /tmp/claude-1000/f6/frozen; git -C $HOME/Desktop/frc_desk_audit archive 405091a6 simulator/frsim | tar -x -C /tmp/claude-1000/f6/frozen
python3 ../eq_check_fbl.py /tmp/claude-1000/f6/frozen/simulator > eq_check_cd050.log 2>&1; tail -6 eq_check_cd050.log
echo "== forward check (torch model vs host build, new values)"; python3 ../forward_check_fbl_r33.py --procs 1 --variants both rom base --out $PWD/forward_check_cd050.json > forward_check_cd050.log 2>&1; tail -4 forward_check_cd050.log
