#!/bin/bash
# F5: make this checkout's simulator/frsim the FROZEN KD simulator: export simulator/frsim from the pinned commit 405091a6 of desk/s1-audit (read only), check episode.py / config.py against the merge list (AUDIT/11_merge_instructions.md section 2 A),
# keep the previous frsim as simulator/frsim.before_freeze_F5, then apply kd_fbl_variant.patch (5 lines: FRSIM_FBL_VARIANT selects the FBL controller variant; default 'both' = unchanged). Nothing is written in the audit worktree.
# usage: install_frozen_frsim.sh   (from anywhere)
set -e
CK=${CK:-$HOME/Desktop/flying_robot_course_fbl}; AUD=${AUD:-$HOME/Desktop/frc_desk_audit}; PIN=405091a6; HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
TMP=$(mktemp -d); git -C "$AUD" archive $PIN simulator/frsim | tar -x -C "$TMP"
echo "7b2b7ec9e0900494054851ba62d71a6da2f9364c22f1a57dd4bdf321ae71f762  $TMP/simulator/frsim/episode.py
da51d3ead80981f920ff49bd1ba6f505ad9fae1523cedb1779683506db3e2e69  $TMP/simulator/frsim/config.py" | sha256sum -c -
[ -e "$CK/simulator/frsim.before_freeze_F5" ] || mv "$CK/simulator/frsim" "$CK/simulator/frsim.before_freeze_F5"; rm -rf "$CK/simulator/frsim"; cp -r "$TMP/simulator/frsim" "$CK/simulator/frsim"
(cd "$CK" && patch -p1 -N --no-backup-if-mismatch < "$HERE/kd_fbl_variant.patch")
(cd "$CK/simulator/frsim" && find . -type f -not -name "*.pyc" -not -path "./__pycache__/*" | sort | while read f; do a=$(sha256sum "$f" | cut -c1-64); b=$(sha256sum "$TMP/simulator/frsim/$f" | cut -c1-64); [ "$a" = "$b" ] || echo "differs from the frozen export: $f"; done)
echo "frsim of $CK is the frozen one (only controllers.py differs, by the 5 variant lines)"; rm -rf "$TMP"
