# F4: environment of one FBL round on the KD tuning model (sourced by fbl_round_adopted.sh / fbl_round_ablation.sh).  KD is a PROPOSAL of the audit, not frozen.
# F4_SIM: parent directory of a frsim package with the opt-in estimator path for FBL (kd_fbl_ekf.patch applied to the audit's simulator/frsim) -- until the common simulator contains the patch, a scratch copy is used.
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 DIFFCOTUNE_THREADS=1 CUDA_VISIBLE_DEVICES=-1
export F4_SIM=${F4_SIM:-$HOME/Desktop/flying_robot_course_fbl/simulator}          # must contain kd_fbl_ekf.patch (FRSIM_FBL_EKF) and the FRSIM_FBL_VARIANT lines of controllers.py. 2026-12-06 fix (gap check 0fab377c): the old default (frc_desk_audit/simulator, the freeze copy) has no variant lines, so every frsim FBL flight (preview) flew 'both'; the FBL checkout's frsim = the freeze files + the variant lines (FROZEN_FRSIM_SHA256.txt)
export PYTHONPATH=$F4_SIM${PYTHONPATH:+:$PYTHONPATH}
export FRSIM_FIRMWARE_BUILD=$HOME/Desktop/flying_robot_course_fbl/simulator/_build/crazyflie-firmware/build FRSIM_FBL_EKF=1
export DIFFCOTUNE_PLANT=r33 FBL_KD_FILE=${FBL_KD_FILE:-$HOME/Desktop/frc_desk_s1gap/experiments/desk_s1_gap/KD_frsim_overrides.json}
