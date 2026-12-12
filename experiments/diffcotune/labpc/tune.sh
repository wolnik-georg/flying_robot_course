#!/bin/bash
# FBL auto-tuning steps on the lab PC. No git commands: pull before, commit and push results/ afterwards.
#   bash experiments/diffcotune/labpc/tune.sh proof           first time: installs its own Python, reruns base round 4, compares with the laptop
#   bash experiments/diffcotune/labpc/tune.sh run base 7      one tuning step (base | rom | both, round of the flights)
#   bash experiments/diffcotune/labpc/tune.sh status          what is running, last lines
#   bash experiments/diffcotune/labpc/tune.sh stop            stops the tuning started by this script
# Everything it installs is in ~/frc_tuning_labpc (delete the folder = gone). Never runs next to CS2.
HERE=$(dirname "$(readlink -f "$0")"); REPO=$(cd "$HERE/../../.." && pwd); BASE=${TUNE_BASE:-$HOME/frc_tuning_labpc}; FH=$BASE/home; UNIT=labpc_tuning
NEED_KB=19000000; die() { echo "STOP: $*"; exit 1; }
busy() { systemctl --user is-active --quiet $UNIT; }
cs2() { pgrep -f '[c]razyflie_server' >/dev/null; }
clean() { env -i HOME="$FH" USER="$USER" PATH="$BASE/env/bin:/usr/bin:/bin" LANG=C.UTF-8 TMPDIR="$BASE/tmp" "$@"; }
free_kb() { awk '/^MemAvailable/{print $2}' /proc/meminfo; }

install_env() {
  mkdir -p "$BASE/tmp" "$FH"; local want; want=$(sha256sum < "$HERE/pkg/requirements.lock" | cut -d' ' -f1)
  if [ "$(cat "$BASE/env.ok" 2>/dev/null)" != "$want" ]; then
    echo "== installing the private Python 3.10 and its packages (about 3 GB download, once)"; rm -rf "$BASE/env" "$BASE/env.ok"
    [ -x "$BASE/uv/bin/uv" ] || python3 -m pip install -q --no-input --target "$BASE/uv" uv || die "could not download uv"
    export UV_PYTHON_INSTALL_DIR=$BASE/python UV_CACHE_DIR=$BASE/uvcache UV_PYTHON_PREFERENCE=only-managed; unset PYTHONPATH
    "$BASE/uv/bin/uv" venv -q --python 3.10.12 "$BASE/env" || die "could not install Python 3.10.12"
    "$BASE/uv/bin/uv" pip install -q --python "$BASE/env/bin/python3" --no-deps --index-strategy unsafe-best-match --extra-index-url https://download.pytorch.org/whl/cu121 -r "$HERE/pkg/requirements.lock" || die "package installation failed"
    echo "$want" > "$BASE/env.ok"
  fi
  (cd "$HERE/pkg" && sha256sum --quiet -c code.sha256) || die "the tuning code in pkg/ is not the released one (git pull?)"
  rm -rf "$FH/Desktop/flying_robot_course_fbl"; mkdir -p "$FH/Desktop/frc_desk_s1gap/experiments/desk_s1_gap"
  cp -r "$HERE/pkg/code" "$FH/Desktop/flying_robot_course_fbl"; cp "$HERE/pkg/KD_frsim_overrides.json" "$FH/Desktop/frc_desk_s1gap/experiments/desk_s1_gap/"
  command -v g++ >/dev/null || die "g++ is missing (sudo apt install g++)"
  clean bash -c 'cd ~/Desktop/flying_robot_course_fbl/experiments/diffcotune/fbl && . ./fbl_round_env.sh && python3 -c "
import sys, torch, numpy, scipy, pandas, yaml
sys.path.insert(0, \"$FRSIM_FIRMWARE_BUILD\"); import cffirmware, frsim
print(\"== environment OK: python\", sys.version.split()[0], \"torch\", torch.__version__, \"numpy\", numpy.__version__)"' || die "the environment test failed"
}

job() {   # runs inside the systemd unit: variant round job-name flights
  local V=$1 N=$2 NAME=$3 L=$4 ST=$BASE/state/$3 RES=$HERE/results/$3 t0=$SECONDS
  clean "$FH/Desktop/flying_robot_course_fbl/experiments/diffcotune/fbl/fbl_round_adopted.sh" "$V" "$N" "$L" "$ST" > "$RES/step.log" 2>&1; local rc=$?
  for d in round_$N round_$((N+1)); do [ -d "$ST/$d" ] && cp -r "$ST/$d" "$RES/"; done
  { echo "job $NAME: exit code $rc, $(( (SECONDS-t0)/60 )) min, $(date '+%Y-%m-%d %H:%M')"
    echo "memory peak: $(awk '{printf "%.1f GB",$1/1e9}' "/sys/fs/cgroup$(cut -d: -f3 /proc/self/cgroup)/memory.peak" 2>/dev/null)"
    [ -f "$ST/round_$((N+1))/gains.yaml" ] && echo "new gains (round $((N+1))) sha256: $(sha256sum < "$ST/round_$((N+1))/gains.yaml" | cut -d' ' -f1)" || echo "NO NEW GAINS WRITTEN"
    cat "$ST/round_$((N+1))/PREVIEW.txt" 2>/dev/null
    if [ "$NAME" = proof ] && [ $rc = 0 ]; then
      if cmp -s "$ST/round_5/gains.yaml" "$HERE/pkg/reference/gains.yaml"; then echo "PROOF: IDENTICAL to the laptop"; else echo "PROOF: DIFFERENT from the laptop (details below; the user decides)"; fi
      python3 "$HERE/pkg/compare_result.py" "$HERE/pkg/reference" "$ST"
    fi; echo "FINISHED"; } > "$RES/summary.txt" 2>&1
}

start() {   # variant round job-name flights
  local V=$1 N=$2 NAME=$3 L=$4 RES=$HERE/results/$3
  busy && die "a tuning step is already running (tune.sh status)"
  cs2 && die "CS2 is running. Tuning never runs next to flights: stop CS2 first"
  [ -f "$HERE/jobs/$NAME/round_$N/state.json" ] || die "job $NAME is not prepared. git pull, or ask the lab agent"
  for f in A1 A8 A4 CIRCLE FIG8; do [ -f "$L/$f.csv" ] || die "flight file missing: $L/$f.csv (git pull?)"; done
  grep -qsx FINISHED "$RES/summary.txt" && die "results/$NAME is already finished. Rename or remove it to run this step again"
  [ "$(free_kb)" -ge $NEED_KB ] || die "only $(( $(free_kb)/1000000 )) GB memory free, 19 GB needed: close programs"
  install_env
  [ "$(free_kb)" -ge $NEED_KB ] || die "only $(( $(free_kb)/1000000 )) GB memory free, 19 GB needed: close programs"
  cs2 && die "CS2 was started meanwhile: stop CS2 first"
  rm -rf "$BASE/state/$NAME" "$RES"; mkdir -p "$BASE/state" "$RES"; cp -r "$HERE/jobs/$NAME" "$BASE/state/$NAME"
  { echo "lab PC, $(date '+%Y-%m-%d %H:%M'), commit $(git -C "$REPO" rev-parse --short HEAD)"; lscpu | grep 'Model name'; uname -r; ldd --version | head -1; g++ --version | head -1; clean python3 -V; } > "$RES/environment.txt" 2>&1
  systemd-run --user --quiet --collect --unit=$UNIT -p MemoryMax=16G -p Nice=19 --setenv=TUNE_BASE="$BASE" --setenv=USER="$USER" /bin/bash "$HERE/tune.sh" _job "$V" "$N" "$NAME" "$L" || die "could not start"
  echo "== $NAME is running (about 45 min). Keep the PC on, do not log out, do not start CS2."
  echo "== You may close this window or press Ctrl+C: the step goes on. Look again with: tune.sh status"
  follow "$NAME"
}

follow() {
  local RES=$HERE/results/$1 last=""; while busy; do local l; l=$(grep -E '^[0-9:]{8} ' "$RES/step.log" 2>/dev/null | tail -1 | cut -c1-150); [ "$l" != "$last" ] && { echo "$l"; last=$l; }; sleep 5; done
  echo; cat "$RES/summary.txt" 2>/dev/null || echo "stopped without a result"; echo; echo "saved in: experiments/diffcotune/labpc/results/$1  (commit and push this folder)"
}

case "$1" in
  proof) (cd "$REPO" && sha256sum --quiet -c "$HERE/pkg/proof_flights.sha256") || die "the base round 4 flight files differ from the laptop (git pull?)"
         start base 4 proof "$REPO/experiments/logs/usd_merged/rounds_kd/FBL/base/round_4" ;;
  run)   case "$2" in base) D=base;; rom) D=rom_cd050;; both) D=both_cd050_nnr01;; *) die "usage: tune.sh run <base|rom|both> <round>";; esac
         [[ "$3" =~ ^[0-9]$ ]] || die "usage: tune.sh run <base|rom|both> <round>"
         grep -qsx "PROOF ACCEPTED" "$HERE/PROOF_ACCEPTED.txt" || die "the proof is not accepted yet, so no real tuning on this PC"
         start "$2" "$3" "$2_r$3" "$REPO/experiments/logs/usd_merged/rounds_kd/FBL/$D/round_$3" ;;
  status) if busy; then echo "running:"; else echo "nothing is running. Last result:"; fi; R=$(ls -td "$HERE"/results/*/ 2>/dev/null | head -1)
          [ -n "$R" ] && { echo "$R"; grep -E '^[0-9:]{8} ' "$R/step.log" 2>/dev/null | tail -3 | cut -c1-150; [ -f "$R/summary.txt" ] && head -5 "$R/summary.txt"; } ;;
  stop)  busy && systemctl --user stop $UNIT && echo "stopped" || echo "nothing is running" ;;
  _job)  shift; job "$@" ;;
  _install) install_env ;;
  *) sed -n 2,7p "$0" ;;
esac
