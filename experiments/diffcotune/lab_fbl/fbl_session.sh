# FBL lab session helper. Usage on the lab PC:   source experiments/diffcotune/lab_fbl/fbl_session.sh
# Then:  fbl_bench | fbl_switch <base|rom|both> <solo|duo> [round, default 0] | fbl_prime | fbl_fly <hover|circle|fig8|a4|a8|a1>
# FBL_DRY=1 prints the hardware commands instead of running them (desk test).
export B=experiments/diffcotune/lab_fbl
export CF5=radio://0/80/2M/E7E7E7BB02 CF2=radio://0/80/2M/E7E7E7E7E9
[ -n "$YAML" ] || export YAML=$(readlink -f $(ros2 pkg prefix crazyflie)/share/crazyflie/config/crazyflies.yaml 2>/dev/null)
export S_BRANCH=${S_BRANCH:-main}
export FBL_STATE=${FBL_STATE:-$HOME/.fbl_session_variant}

# 2026-12-07 (refit: C_D 0.50 for rom / both, retrained net for both): state dir per variant. base continues in FBLbase; rom and both restart in NEW dirs (the old FBLrom / FBLboth stay as the pre-refit record).
# Override with FBL_DIR_BASE / FBL_DIR_ROM / FBL_DIR_BOTH if needed.
_fbl_dir() { case "$1" in base) echo ${FBL_DIR_BASE:-FBLbase};; rom) echo ${FBL_DIR_ROM:-FBLrom_cd050};; both) echo ${FBL_DIR_BOTH:-FBLboth_cd050_nnr01};; esac; }
_fbl_run() { if [ -n "$FBL_DRY" ]; then echo "[dry] $*"; else "$@"; fi; }
_fbl_cs2_off() { if [ -z "$FBL_DRY" ] && pgrep -f crazyflie_server >/dev/null; then echo "STOP: CS2 is running. Stop it first, then repeat this command."; return 1; fi; }

_fbl_branch() {   # $1 = crazyswarm2 branch that holds the right yaml (study_FBL_stock for FBL, $S_BRANCH=main for S0-S3); the merged-gains edit of the yaml is discarded and rewritten by the switch
  local R; R=$(git -C "$(dirname "$YAML")" rev-parse --show-toplevel 2>/dev/null) || { echo "yaml is not in a git repo"; return 1; }
  local F; F=$(realpath --relative-to="$R" "$YAML")
  [ "$(git -C "$R" branch --show-current)" = "$1" ] && return 0
  git -C "$R" checkout -- "$F" && git -C "$R" checkout "$1" || { echo "STOP: could not check out $1 in $R"; return 1; }
  echo "crazyswarm2 branch -> $1"
}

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
  _fbl_branch study_FBL_stock || return 1
  local FR=$B/$(_fbl_dir $V)/round_$RN/gains.yaml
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
  local FR=$B/$(_fbl_dir $V)/round_${RN:-0}/gains.yaml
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

s_switch() {   # s_switch S0|S1|S2|S3 solo|duo <round>   (CS2 stopped; afterwards launch CS2 and fly)
  local C=$1 M=$2 RN=$3 T=experiments/diffcotune/lab
  case "$C" in S0|S1|S2|S3) ;; *) echo "usage: s_switch <S0|S1|S2|S3> <solo|duo> <round>"; return 1;; esac
  case "$M" in solo|duo) ;; *) echo "usage: s_switch <S0|S1|S2|S3> <solo|duo> <round>"; return 1;; esac
  [ -n "$RN" ] || { echo "usage: s_switch <S0|S1|S2|S3> <solo|duo> <round>"; return 1; }
  _fbl_cs2_off || return 1
  local FR=$T/kd_round1/$C/round_$RN/gains.yaml
  [ -f "$FR" ] || { echo "missing $FR (git pull?)"; return 1; }
  _fbl_branch $S_BRANCH || return 1
  fbl_off || return 1
  if [ "$M" = solo ]; then python3 flying_drone_stack/tools/set_tree_strategy.py $C --yaml $YAML --solo || return 1
  else python3 flying_drone_stack/tools/set_tree_strategy.py $C --yaml $YAML || return 1; fi
  python3 $T/apply_gains.py merge --fragment $FR --yaml $YAML || return 1
  if [ -n "$FBL_DRY" ]; then echo "[dry] cp $YAML.new $YAML"; else cp "$YAML.new" "$YAML" || return 1; fi
  python3 flying_drone_stack/tools/lab_check_strategy.py || return 1
  echo "$C $RN" > $FBL_STATE.s
  _fbl_run python3 $B/session_helpers/s_prime.py prime --uri $CF5 --fragment $FR --strategy $C || return 1
  echo "== $C round $RN ($M) ready (gains + switches written to cf5 and read back). Launch CS2, then fly. s_check = optional re-read after CS2 is up (stop CS2 first)."
}

s_check() {   # CS2 stopped: read back what the drone really has (15 gains, controller 9, indi, rnn.en)
  local C RN; read C RN < $FBL_STATE.s 2>/dev/null; [ -n "$C" ] || { echo "run s_switch first"; return 1; }
  _fbl_cs2_off || return 1
  _fbl_run python3 experiments/diffcotune/lab/apply_gains.py readback --uri $CF5 --fragment experiments/diffcotune/lab/kd_round1/$C/round_$RN/gains.yaml && echo "== $C round $RN read back. Launch CS2 and fly (fbl_fly a1 a8 a4 / circle fig8)."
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

# ---- 2026-12-07 flash day: img_check | img_flash | img_verify | deck_check | bench_all  (all with FBL_DRY=1 for a dry run) ----
export IMG=${IMG:-flying_drone_stack/firmware_app/build_artifacts/fbl_v2b_dshot_usd128_nnr01_candidate.bin}
export IMG_SHA=460752948c2518ba005e59e984395a77cbb13eccba4fb95a256c0b8cc64fe011

img_check() {   # the image file on this PC has the right sha256
  [ -f "$IMG" ] || { echo "STOP: $IMG missing (copy the .bin from the laptop, it is not in git)"; return 1; }
  local H; H=$(sha256sum "$IMG" | cut -d' ' -f1)
  [ "$H" = "$IMG_SHA" ] && echo "image sha OK ($H)" || { echo "STOP: image sha $H, expected $IMG_SHA"; return 1; }
}

img_flash() {   # CS2 stopped, fresh batteries: flashes cf5, then cf_second, asks you to power-cycle each
  _fbl_cs2_off || return 1; img_check || return 1
  local U N
  for U in $CF5 $CF2; do
    echo "== flashing $U"; _fbl_run cfloader flash "$IMG" stm32-fw -w $U || { echo "STOP: flash failed on $U"; return 1; }
    [ -n "$FBL_DRY" ] || read -r -p "Power-cycle that drone (battery out/in), wait for the boot beep, then press Enter: " N
  done
  echo "== both flashed. Next: img_verify"
}

img_verify() {  # console line "Using ... (9) controller" on both drones (a parameter read-back is not enough)
  _fbl_cs2_off || return 1
  _fbl_run python3 flying_drone_stack/tools/check_active_controller.py $CF5 9 && _fbl_run python3 flying_drone_stack/tools/check_active_controller.py $CF2 9 && echo "== controller 9 verified on both. Next: bench_all"
}

deck_check() {  # uSD deck + log state of both drones
  _fbl_cs2_off || return 1
  _fbl_run python3 flying_drone_stack/tools/check_usd_deck.py $CF5 && _fbl_run python3 flying_drone_stack/tools/check_usd_deck.py $CF2 && echo "== decks OK (usd.bcUSD MISSING on cf_second is the known harmless case)"
}

bench_all() { fbl_bench && echo "== bench PASS on both. Next: fbl_switch base solo 4, launch CS2, fbl_fly hover"; }

echo "FBL helpers loaded. YAML=$YAML"
echo "  S controllers: s_switch <S0..S3> <solo|duo> <round> | s_check"
echo "  fbl_bench | fbl_switch <base|rom|both> <solo|duo> [round] | fbl_prime | fbl_fly <hover|circle|fig8|a4|a8|a1>"
echo "  flash day: img_check | img_flash | img_verify | deck_check | bench_all   (runsheet: lab_fbl/LABDAY_2026-12-07.md)"
