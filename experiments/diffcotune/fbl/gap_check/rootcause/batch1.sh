#!/bin/bash
# root-cause batch 1 (frozen KD sim, runtime options only): which element makes the lag; which element makes the authors' gains unstable
run() { tag=$1; shift; env "$@" python3 probe.py ${SC:-CIRCLE} 0 b1_${SC:-CIRCLE}_$tag.npz 2>&1 | grep -v -i "warn\|cuda" | tail -1; }
for SC in CIRCLE FIG8; do export SC
run p1_base X=0
run p1_velscale PROBE_VEL=scale:0.9346
run p1_velpos PROBE_VEL=pos
run p1_nodrag PROBE_OVR='{"lin_drag_s":0.0}'
run p1_nodrag_velpos PROBE_VEL=pos PROBE_OVR='{"lin_drag_s":0.0}'
done
export SC=CIRCLE
run au_base PROBE_GAINS=authors
run au_velpos PROBE_GAINS=authors PROBE_VEL=pos
run au_nonoise PROBE_GAINS=authors PROBE_NOISE=0
run au_noekf PROBE_GAINS=authors PROBE_OVR='{"ekf_on":0.0}'
run au_fastmotor PROBE_GAINS=authors PROBE_OVR='{"motor_lag_ms":5.0,"motor_lag_down_ms":5.0}'
run au_nocmddelay PROBE_GAINS=authors PROBE_OVR='{"command_delay_ms":0.0,"hl_hold_ticks":0}'
run au_nogyrofilt PROBE_GAINS=authors PROBE_OVR='{"gyro_imu_bw_hz":0,"gyro_lpf_hz":0}'
run au_noekf_nonoise PROBE_GAINS=authors PROBE_NOISE=0 PROBE_OVR='{"ekf_on":0.0}'
run au_fastmotor_noekf PROBE_GAINS=authors PROBE_OVR='{"ekf_on":0.0,"motor_lag_ms":5.0,"motor_lag_down_ms":5.0}'
for h in 0.5 0.75; do run half$h PROBE_GAINS="{\"kp_xy\":$(python3 -c "print(56*$h)"),\"kv_xy\":$(python3 -c "print(38*$h)"),\"ki_xy\":$(python3 -c "print(48*$h)"),\"kp_z\":11.25,\"kv_z\":5.4,\"ki_z\":12.0}"; done
python3 probe_stats.py b1_*.npz
