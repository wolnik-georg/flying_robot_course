#!/bin/bash
DC=$(readlink -f ../..); LF=$DC/lab_fbl; Y=/tmp/claude-1000/f6/study_FBL_stock.yaml
echo "== preflight"; for v in base rom both; do /usr/bin/python3 $LF/preflight.py --controller FBL --variant $v --method ours21 --yaml $Y > preflight_$v.log 2>&1; echo "$v: $(tail -1 preflight_$v.log) | $(grep -c '^\[FAIL\]' preflight_$v.log) FAIL"; done
echo "== eq"; python3 eq_cd050.py /tmp/claude-1000/f6/frozen/simulator > eq_cd050.log 2>&1; cat eq_cd050.log
echo "== round.py state / argument check on the new dirs (empty logs folder: must pass the state asserts and stop at the missing flights.json)"
mkdir -p /tmp/claude-1000/emptylogs; for vd in "rom FBLrom_cd050" "both FBLboth_cd050_nnr01"; do set -- $vd; rm -rf /tmp/claude-1000/st_$2; cp -r $LF/$2 /tmp/claude-1000/st_$2; (cd .. && ./fbl_round_adopted.sh $1 0 /tmp/claude-1000/emptylogs /tmp/claude-1000/st_$2 2>&1 | grep -v -i "warn\|cuda\|return torch" | tail -2 | cut -c1-200); done
