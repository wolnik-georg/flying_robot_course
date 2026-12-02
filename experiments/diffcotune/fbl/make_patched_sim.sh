#!/bin/bash
# F4: build the scratch copy of the audit's frsim used by the FBL gates and rounds (read-only source, nothing written in the audit worktree): audit simulator/frsim + kd_fbl_ekf.patch (FBL on the S0-S3 estimator path, env FRSIM_FBL_EKF=1)
# + kd_fbl_variant.patch (env FRSIM_FBL_VARIANT = base | rom | both, default both = unchanged). When the common simulator contains both patches, F4_SIM can point to it and this script is not needed.
# usage: make_patched_sim.sh <target dir>   -> <target dir>/frsim ; then export F4_SIM=<target dir>
set -e; [ $# -eq 1 ] || { echo "usage: $0 <target dir>"; exit 2; }
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"; SRC=${AUDIT_SIM:-$HOME/Desktop/frc_desk_audit/simulator}
mkdir -p "$1"; rm -rf "$1/frsim"; cp -r "$SRC/frsim" "$1/frsim"; rm -rf "$1/frsim/__pycache__"
cd "$1"
for p in kd_fbl_ekf.patch kd_fbl_variant.patch; do          # -N: a patch that the source already contains (the audit applied kd_fbl_ekf.patch in commit 146389ae) is skipped, not reversed
  if patch -p2 -N --dry-run -s < "$HERE/$p" > /dev/null 2>&1; then patch -p2 -N -s --no-backup-if-mismatch < "$HERE/$p"; echo "applied $p"; else echo "skipped $p (already contained or not applicable)"; fi
done
echo "patched frsim in $1/frsim; export F4_SIM=$1"
