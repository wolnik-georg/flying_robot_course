#!/bin/bash
# Part B3 (desk only, NOT flashed): image candidate = the a152c922 source (fbl_v2b_dshot_fw + usddeck_limit128_ring16k_AB.patch) with ONLY fw/src/modules/src/fbl_nn_weights.c replaced.
# Scratch copy (untracked) under build_scratch/, bind-mounted at the original absolute path in a private user+mount namespace (REPORT_59 reproduce_build_ns.sh method: the image embeds __FILE__ paths and the git revision).
# Step 1 builds the unchanged source and must reproduce a152c922 byte for byte; step 2 builds the candidate. usage: build_candidate.sh <new fbl_nn_weights.c>
set -e; NEW=$(readlink -f "$1"); HERE=$(dirname "$(readlink -f "$0")"); SCR=$HERE/build_scratch/fw_tree; NPZ=$HOME/Desktop/flying_robot_course/experiments/analysis/out/ns2_pilot2_2026-10-17/full_bank_c1_complete.npz
PATCH=$HOME/Desktop/frc_desk_s1gap/experiments/desk_s1_gap/proposal/lab_pkg/firmware/usddeck_limit128_ring16k_AB.patch
[ -n "$1" ] && [ -f "$NEW" ] || { echo "usage: $0 <fbl_nn_weights.c>"; exit 2; }
if [ ! -d "$SCR" ]; then mkdir -p "$HERE/build_scratch"; cp -a $HOME/Desktop/fbl_v2b_dshot_fw "$SCR"; (cd "$SCR/fw" && patch -p1 < "$PATCH"); fi
build() {  # build <tag>
  unshare -rm bash -c "
  mount --bind $SCR /home/georg/Desktop/fbl_v2b_dshot_fw || exit 11
  cd /home/georg/Desktop/fbl_v2b_dshot_fw/stack/firmware_app
  export PATH=$HOME/.cargo/bin:\$PATH CARGO_NET_OFFLINE=true HOME=$HOME
  make all-rnn-flash CRAZYFLIE_BASE=/home/georg/Desktop/fbl_v2b_dshot_fw/fw RNN_WEIGHTS_NPZ=$NPZ -j4 > $HERE/build_scratch/build_\$0.log 2>&1; echo \"exit \$?\" >> $HERE/build_scratch/build_\$0.log
  mkdir -p $HERE/build_scratch/out_\$0; cp build/cf21bl.elf build/cf21bl.bin build/cf21bl.map $HERE/build_scratch/out_\$0/" "$1"
}
cp "$HOME/Desktop/fbl_v2b_dshot_fw/fw/src/modules/src/fbl_nn_weights.c" "$SCR/fw/src/modules/src/fbl_nn_weights.c"; build base
sha256sum "$HERE/build_scratch/out_base/cf21bl.bin"
cp "$NEW" "$SCR/fw/src/modules/src/fbl_nn_weights.c"; build cand
sha256sum "$HERE/build_scratch/out_cand/cf21bl.bin"
