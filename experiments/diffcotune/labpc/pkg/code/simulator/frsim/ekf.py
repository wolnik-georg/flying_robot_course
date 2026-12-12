"""Flown Kalman estimator (estimator_kalman.c task + kalman_core.c / mm_pose.c) driven through the firmware bindings: the filter itself is the compiled C of the flown build, only the
task glue (sub-sampling, 100 Hz predict, process noise every step, queued pose updates, externalize, one-step stale read) is Python.  REPORT_30.

Per 1 ms stabilizer step k (stabilizer.c:303-358) the controller reads `taskEstimatorState` written by the task iteration of step k-1 (estimator_kalman.c:285-296); the iteration of step k runs after the
sensors of step k were enqueued (sensorsAcquire first).  Order inside one iteration (estimator_kalman.c:122-176): predict if nowMs >= nextPredictionMs (sub-sampled means of the gyro / acc since the last
predict), process noise, dequeue (gyro / acc into the sub-samplers, poses into updateWithPose), finalize, bounds check, externalize.
"""
import numpy as np


class KalmanEstimator:
    PREDICT_MS = 10

    def __init__(self, fw, start_pos, rng, pos_std=1e-3, quat_std=0.05, pos_noise=0.0, quat_noise=0.0, latency_ms=0, mocap_period_ms=10, mocap_phase_ms=0, preroll_ms=500, start_q=(0.0, 0.0, 0.0, 1.0), generate=True, max_pos=100.0, max_vel=10.0, preroll_flying=False):
        self.fw = fw; self.rng = rng; self.pos_noise = pos_noise; self.quat_noise = quat_noise; self.latency = int(latency_ms); self.period = int(mocap_period_ms); self.phase = int(mocap_phase_ms)
        self.max_pos = max_pos; self.max_vel = max_vel; self.start_q = np.array(start_q, float); self.generate = generate
        self.params = fw.kalmanCoreParams_t(); fw.kalmanCoreDefaultParams(self.params)
        self.params.initialX, self.params.initialY, self.params.initialZ = [float(v) for v in start_pos]
        self.params.initialYaw = float(np.arctan2(2 * (start_q[3] * start_q[2] + start_q[0] * start_q[1]), 1 - 2 * (start_q[1] ** 2 + start_q[2] ** 2)))
        self.core = fw.kalmanCoreData_t(); fw.kalmanCoreInit(self.core, self.params, 0)
        self.sa, self.sg = fw.Axis3fSubSampler_t(), fw.Axis3fSubSampler_t()
        fw.axis3fSubSamplerInit(self.sa, 9.81); fw.axis3fSubSamplerInit(self.sg, np.pi / 180.0)
        self.acc_latest = fw.Axis3f(); self.acc_latest.z = 1.0
        self.task_state = fw.state_t(); self.pose = fw.poseMeasurement_t(); self.pose.stdDevPos = float(pos_std); self.pose.stdDevQuat = float(quat_std)
        self.a3 = fw.Axis3f(); self.g3 = fw.Axis3f()
        self.next_pred = 0; self.now = 0; self.hist = []; self.flying = False     # (pos, quat xyzw) of the true state per step, for the mocap latency
        self.start = np.array(start_pos, float)
        self.flying = bool(preroll_flying)
        for k in range(int(preroll_ms)): self._iter(np.zeros(3), np.array([0.0, 0.0, 1.0]), self.start, self.start_q, preroll=True)
        self.hist = []

    def _iter(self, gyro_deg, acc_g, true_pos, true_q, preroll=False, pose_ext=None):
        fw = self.fw; now = self.now
        # sensors of this step are enqueued first (sensorsAcquire), the task consumes them after predict in the same iteration
        if not preroll: self.hist.append((true_pos.copy(), true_q.copy()))
        if now >= self.next_pred:
            fw.axis3fSubSamplerFinalize(self.sa); fw.axis3fSubSamplerFinalize(self.sg)
            fw.kalmanCorePredict(self.core, self.params, self.sa.subSample, self.sg.subSample, now, bool(self.flying))
            self.next_pred = now + self.PREDICT_MS
        fw.kalmanCoreAddProcessNoise(self.core, self.params, now)
        # queue: gyro, acc
        self.g3.x, self.g3.y, self.g3.z = [float(v) for v in gyro_deg]; fw.axis3fSubSamplerAccumulate(self.sg, self.g3)
        self.a3.x, self.a3.y, self.a3.z = [float(v) for v in acc_g]; fw.axis3fSubSamplerAccumulate(self.sa, self.a3)
        self.acc_latest.x, self.acc_latest.y, self.acc_latest.z = self.a3.x, self.a3.y, self.a3.z
        # queue: pose at the mocap rate (captured `latency` ms ago)
        if pose_ext is not None or ((self.generate or preroll) and (now - self.phase) % self.period == 0):
            if pose_ext is not None: p, q = np.asarray(pose_ext[0], float), np.asarray(pose_ext[1], float)
            elif preroll: p, q = self.start, self.start_q
            else:
                j = max(len(self.hist) - 1 - self.latency, 0); p, q = self.hist[j]
            p = p + (self.rng.normal(0, self.pos_noise, 3) if self.pos_noise > 0 else 0.0)
            q = q + (self.rng.normal(0, self.quat_noise, 4) if self.quat_noise > 0 else 0.0); q = q / np.linalg.norm(q)
            pose = self.pose; pose.x, pose.y, pose.z = [float(v) for v in p]; pose.quat.x, pose.quat.y, pose.quat.z, pose.quat.w = [float(v) for v in q]
            fw.kalmanCoreUpdateWithPose(self.core, pose)
        fw.kalmanCoreFinalize(self.core)
        fw.kalmanCoreExternalizeState(self.core, self.task_state, self.acc_latest)
        self.now += 1

    def step(self, gyro_deg, acc_g, true_pos, true_q, pose=None, flying=None):
        """Advance one 1 ms step; returns the state the controller of THIS step reads (the previous iteration's output), then runs this step's task iteration."""
        out = self._snapshot()
        if flying is not None: self.flying = bool(flying)
        self._iter(gyro_deg, acc_g, np.asarray(true_pos, float), np.asarray(true_q, float), pose_ext=pose)
        return out

    def _snapshot(self):
        s = self.task_state
        return dict(pos=(s.position.x, s.position.y, s.position.z), vel=(s.velocity.x, s.velocity.y, s.velocity.z), acc=(s.acc.x, s.acc.y, s.acc.z),
                    q=(s.attitudeQuaternion.x, s.attitudeQuaternion.y, s.attitudeQuaternion.z, s.attitudeQuaternion.w), rpy=(s.attitude.roll, s.attitude.pitch, s.attitude.yaw))
