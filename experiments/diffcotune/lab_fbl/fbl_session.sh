# FBL lab session helper. Usage on the lab PC:   source experiments/diffcotune/lab_fbl/fbl_session.sh
# Then:  fbl_bench | fbl_switch <base|rom|both> <solo|duo> [round, default 0] | fbl_prime | fbl_fly <hover|circle|fig8|a4|a8|a1>
# FBL_DRY=1 prints the hardware commands instead of running them (desk test).
export B=experiments/diffcotune/lab_fbl
export CF5=radio://0/80/2M/E7E7E7BB02 CF2=radio://0/80/2M/E7E7E7E7E9
[ -n "$YAML" ] || export YAML=$(readlink -f $(ros2 pkg prefix crazyflie)/share/crazyflie/config/crazyflies.yaml 2>/dev/null)
export FBL_STATE=${FBL_STATE:-$HOME/.fbl_session_variant}

_fbl_run() { if [ -n "$FBL_DRY" ]; then echo "[dry] $*"; else "$@"; fi; }
_fbl_cs2_off() { if [ -z "$FBL_DRY" ] && pgrep -f crazyflie_server >/dev/null; then echo "STOP: CS2 is running. Stop it first, then repeat this command."; return 1; fi; }

fbl_bench() {   # props OFF, CS2 stopped, both drones one after the other: PASS = t_us_max < 1000
  _fbl_cs2_off || return 1
  _fbl_run python3 flying_drone_stack/tools/fbl_bench_check_v2.py $CF5 --props-off && _fbl_run python3 flying_drone_stack/tools/fbl_bench_check_v2.py $CF2 --props-off
}

_fbl_set_cf2() {   # $1 = true|false : only the 'enabled:' value of the cf_second block of $YAML changes
  python3 - "$YAML" "$1" <<'PY'
import sys, re
p, val = sys.argv[1], sys.argv[2]
L = open(p).read().split('\n'); i = next(k for k, l in enumerate(L) if re.match(r'^  cf_second:\s*(#.*)?$', l))
j = next(k for k in range(i + 1, len(L)) if re.match(r'^    enabled:\s*(true|false)', L[k]))
new = re.sub(r'^(    enabled:\s*)(true|false)', lambda m: m.group(1) + val, L[j], count=1)
if new == L[j]: print('cf_second enabled is already', val)
else: L[j] = new; open(p, 'w').write('\n'.join(L)); print('cf_second enabled:', val)
PY
}

fbl_switch() {   # fbl_switch base|rom|both solo|duo [round]   (CS2 stopped; afterwards launch CS2 as usual)
  local V=$1 M=$2 RN=${3:-0}
  case "$V" in base|rom|both) ;; *) echo "usage: fbl_switch <base|rom|both> <solo|duo>"; return 1;; esac
  case "$M" in solo|duo) ;; *) echo "usage: fbl_switch <base|rom|both> <solo|duo>"; return 1;; esac
  _fbl_cs2_off || return 1
  local FR=$B/FBL$V/round_$RN/gains.yaml
  [ -f "$FR" ] || { echo "missing $FR (git pull?)"; return 1; }
  if [ "$M" = solo ]; then _fbl_set_cf2 false; else _fbl_set_cf2 true; fi || return 1
  python3 $B/apply_gains_fbl.py merge --fragment $FR --yaml $YAML || return 1
  if [ -n "$FBL_DRY" ]; then echo "[dry] cp $YAML.new $YAML"; else cp "$YAML.new" "$YAML" || return 1; fi
  echo "$V $RN" > $FBL_STATE
  _fbl_run python3 $B/session_helpers/fbl_prime_v2b.py prime --uri $CF5 --fragment $FR || return 1
  _fbl_run python3 $B/apply_gains_fbl.py readback --uri $CF5 --fragment $FR || return 1
  echo "== FBL $V round $RN ($M) ready. Launch CS2 now, then fly. After every cf5 battery swap: stop CS2, fbl_prime, launch CS2."
}

fbl_prime() {   # after every cf5 power cycle (battery swap), CS2 stopped
  local V RN; read V RN < $FBL_STATE 2>/dev/null; [ -n "$V" ] || { echo "run fbl_switch first"; return 1; }
  _fbl_cs2_off || return 1
  local FR=$B/FBL$V/round_${RN:-0}/gains.yaml
  _fbl_run python3 $B/session_helpers/fbl_prime_v2b.py prime --uri $CF5 --fragment $FR && _fbl_run python3 $B/apply_gains_fbl.py readback --uri $CF5 --fragment $FR && echo "== primed ($V round ${RN:-0}). Launch CS2."
}

fbl_off() {   # BEFORE switching to an S controller after FBL flights: ctrlFbl.en -> 0 in $YAML (FBL runs inside the S controller; en 1 would silently fly FBL). CS2 stopped.
  _fbl_cs2_off || return 1
  python3 - "$YAML" <<'PY'
import sys, re
p = sys.argv[1]; L = open(p).read().split('\n')
i = next((k for k, l in enumerate(L) if re.match(r'^      ctrlFbl:\s*(#.*)?$', l)), None)
if i is None: print('no ctrlFbl block in the yaml: nothing to do'); sys.exit(0)
n = 0
for k in range(i + 1, len(L)):
    if re.match(r'^        \S', L[k]) is None and L[k].strip() and not L[k].lstrip().startswith('#'): break
    m = re.match(r'^(        en:\s*)(\S+)(.*)$', L[k])
    if m: L[k] = m.group(1) + '0' + m.group(3); n += 1
open(p, 'w').write('\n'.join(L)); print('ctrlFbl en set to 0 (%d line)' % n)
PY
}

fbl_fly() {   # CS2 running; hover/circle/fig8 = solo (cf_second off), a4/a8/a1 = duo
  case "$1" in
    hover)  _fbl_run ros2 run crazyflie_examples simple_flight -- --trajectory hover --duration 15 --height 0.5 ;;
    circle) _fbl_run python3 experiments/diffcotune/lab/fly_file.py --cell CIRCLE --check --yaml $YAML && _fbl_run python3 experiments/diffcotune/lab/fly_file.py --cell CIRCLE --yaml $YAML ;;
    fig8)   _fbl_run python3 experiments/diffcotune/lab/fly_file.py --cell FIG8 --check --yaml $YAML && _fbl_run python3 experiments/diffcotune/lab/fly_file.py --cell FIG8 --yaml $YAML ;;
    a4) _fbl_run ros2 run crazyflie_examples run_formation --scenario A4 --dz 0.4 --speed 0.35 --offset 0.125 --motion line --rotate 90 --height 0.5 --auto-center --yes ;;
    a8) _fbl_run ros2 run crazyflie_examples run_formation --scenario A8 --dz 0.375 --passes 4 --height 0.5 --auto-center --yes ;;
    a1) _fbl_run ros2 run crazyflie_examples run_formation --scenario A1 --dz 0.375 --hold 15.0 --height 0.5 --auto-center --yes ;;
    *) echo "usage: fbl_fly <hover|circle|fig8|a4|a8|a1>"; return 1 ;;
  esac
}
echo "FBL helpers loaded. YAML=$YAML"
echo "  fbl_off (before S controllers after FBL) | fbl_bench | fbl_switch <base|rom|both> <solo|duo> [round] | fbl_prime | fbl_fly <hover|circle|fig8|a4|a8|a1>"
