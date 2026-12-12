#!/bin/bash
# Lab PC check for the auto-tuning: reads hardware and software, installs and changes nothing.
#   bash experiments/diffcotune/labpc/check.sh            check, save the result file, commit and push that one file
#   bash experiments/diffcotune/labpc/check.sh --no-push  check and save only
cd "$(dirname "$(readlink -f "$0")")" || exit 1
OUT=results/check_$(date +%Y-%m-%d_%H-%M-%S).txt; mkdir -p results
NEED_GB=19     # free memory one FBL step needs at its start (it uses about 13 GB)
NEED_DISK=10
line() { printf '%-18s %s\n' "$1" "$2"; }

check() {
  echo "LAB PC CHECK $(date '+%Y-%m-%d %H:%M')"
  echo "--- hardware"
  line "processor" "$(lscpu | sed -n 's/^Model name: *//p' | head -1)"
  line "cores / threads" "$(lscpu -p=CORE,SOCKET | grep -v '^#' | sort -u | wc -l) / $(nproc --all)"
  line "max MHz" "$(lscpu | sed -n 's/^CPU max MHz: *//p')"
  line "avx2 / avx512" "$(grep -qw avx2 /proc/cpuinfo && echo yes || echo no) / $(grep -qw avx512f /proc/cpuinfo && echo yes || echo no)"
  line "load now" "$(cut -d' ' -f1-3 /proc/loadavg)"
  TOTAL=$(awk '/^MemTotal/{printf "%d",$2/1048576}' /proc/meminfo); AVAIL=$(awk '/^MemAvailable/{printf "%d",$2/1048576}' /proc/meminfo)
  DISK=$(df -BG --output=avail "$HOME" | tail -1 | tr -dc 0-9)
  line "memory total" "$TOTAL GB"; line "memory free now" "$AVAIL GB"; line "disk free (home)" "$DISK GB"
  echo "--- software"
  line "system" "$(sed -n 's/^PRETTY_NAME=//p' /etc/os-release | tr -d '"'), kernel $(uname -r)"
  line "glibc" "$(ldd --version | head -1 | awk '{print $NF}')"
  line "python3" "$(python3 -V 2>&1) ($(command -v python3))"
  line "other pythons" "$(ls /usr/bin/python3.[0-9]* "$HOME"/.pyenv/versions 2>/dev/null | tr '\n' ' ')"
  line "pip" "$(python3 -m pip --version 2>&1 | head -1 | cut -d' ' -f1-2)"
  for p in torch numpy scipy pandas PyYAML matplotlib; do line "  $p" "$(python3 -c "import importlib.metadata as m; print(m.version('$p'))" 2>/dev/null || echo 'not installed')"; done
  MEMLIM=no; systemd-run --user --scope --quiet -p MemoryMax=1G true >/dev/null 2>&1 && MEMLIM=yes
  line "memory limit" "$MEMLIM (systemd-run --user)"
  NET=no; python3 -c "import urllib.request as u; u.urlopen('https://pypi.org/simple/pip/', timeout=10)" >/dev/null 2>&1 && NET=yes
  line "python packages" "download possible: $NET"
  line "CS2 running" "$(pgrep -f '[c]razyflie_server' >/dev/null && echo 'yes (tuning must not run next to it)' || echo no)"
  line "speed test" "$(python3 -c "
import time; t=time.perf_counter(); s=0
for i in range(20000000): s+=i*i%7
print('%.2f s' % (time.perf_counter()-t))" 2>&1 | tail -1)"
  echo "--- largest programs in memory"
  ps -eo rss,comm --sort=-rss | awk 'NR>1 && NR<7 {printf "  %.1f GB  %s\n",$1/1048576,$2}'
  echo "--- result"
  [ "$TOTAL" -ge "$NEED_GB" ] && M1=OK || M1="TOO SMALL"; line "memory size" "$M1 (need $NEED_GB GB)"
  [ "$AVAIL" -ge "$NEED_GB" ] && M2=OK || M2="not enough free right now, close programs"; line "memory free" "$M2"
  [ "$DISK" -ge "$NEED_DISK" ] && D=OK || D="TOO SMALL"; line "disk" "$D (need $NEED_DISK GB)"
  line "memory limit" "$([ $MEMLIM = yes ] && echo OK || echo 'not available')"
  line "download" "$([ $NET = yes ] && echo OK || echo 'not available, packages must be copied')"
}
check 2>&1 | tee "$OUT"
echo; echo "saved: experiments/diffcotune/labpc/$OUT"
[ "$1" = "--no-push" ] && exit 0
if git add -f "$OUT" && git commit -q -m "Lab PC check result" -- "$OUT" && git pull -q --no-rebase --no-edit && git push -q; then echo "pushed. Tell the lab agent: check done"
else echo "NOT pushed. Please run: git pull && git push"; fi
