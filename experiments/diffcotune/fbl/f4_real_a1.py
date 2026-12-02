import sys, json, glob, numpy as np, pandas as pd
sys.dont_write_bytecode = True
sys.path.insert(0, '/home/georg/Desktop/frc_desk_audit/experiments/desk_s1_gap')
import kd_replay as K
REPO = K.REPO
def one(path):
    d = pd.read_csv(path, comment='#'); p = [c.split('.')[0] for c in d.columns if c.endswith('.est_qx') and c.startswith('cf5')][0] + '.'
    g = lambda n: d[p + n].values; t = d['t'].values
    pos = np.c_[g('x'), g('y'), g('z')]; ref = np.c_[g('ctrltarget_x'), g('ctrltarget_y'), g('ctrltarget_z')]; q = np.c_[g('est_qx'), g('est_qy'), g('est_qz'), g('est_qw')]
    hov = (ref[:, 2] > 0.95 * ref[:, 2].max()) & (g('z') > 0.5 * ref[:, 2].max()); t0 = t[hov][0]; m = hov & (t > t0 + 2.0) & (t <= t0 + 15.0); rx, ry = K.eul(q)   # hover part: setpoint at its plateau, from 2 s after it is reached
    # dominant roll/pitch frequency in 1-15 Hz after removing the mean
    r = rx[m] - rx[m].mean(); tu = np.arange(t[m][0], t[m][-1], 0.01); ru = np.interp(tu, t[m], rx[m]); ru -= ru.mean(); sp = np.abs(np.fft.rfft(ru * np.hanning(len(ru)))) ** 2; fr = np.fft.rfftfreq(len(ru), 0.01); b = (fr > 1) & (fr < 20)
    return dict(pos_cm=100 * np.sqrt(np.mean(np.sum((pos[m] - ref[m]) ** 2, 1))), xy_cm=100 * np.sqrt(np.mean(np.sum((pos[m, :2] - ref[m, :2]) ** 2, 1))), att=np.sqrt(np.mean(rx[m] ** 2 + ry[m] ** 2)),
                att_std=np.sqrt(np.var(rx[m]) + np.var(ry[m])), f_dom=float(fr[b][np.argmax(sp[b])]), dz=float(np.mean(g('z')[m] - g('ctrltarget_z')[m])))
rows = []
for b in ['bank_unseen_S0_2026-10-23', 'bank_unseen_S1_2026-10-23', 'bank_unseen_S3_2026-10-23', 'bank_unseen_S3S2_2026-10-23', 'bank_fbl_b1_ours_2026-10-26', 'bank_fbl_bV_learned_2026-10-26']:
    for f in json.load(open(REPO / 'experiments/logs' / b / 'training_manifest.json'))['flights']:
        if f['scenario'] != 'A1': continue
        meta = json.load(open(REPO / 'experiments/logs' / ('A1_%s_%s.meta.json' % (f['date'], f['stamp']))))
        o = one(REPO / f['path']); o.update(bank=b[5:], folder=f['folder'], dz=meta['params']['dz']); rows.append(o)
df = pd.DataFrame(rows); pd.set_option('display.width', 200); print(df.round(2).to_string(index=False)); print(df.groupby('bank')[['pos_cm', 'att', 'att_std', 'f_dom']].mean().round(2))
df.to_csv(K.OUT / 'real_a1_levels.csv', index=False)
