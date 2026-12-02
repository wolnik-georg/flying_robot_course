#!/usr/bin/env python3
"""Step 5: the plots of the short meeting doc (how the loop works, simulator fit, simulator against the real flights, first tuning step).
Reads out/numbers.json (s3), out/replay_kd.npz (s0), one merged flight, and the committed desk rounds of the sim agent (REPORT_79:
frozen simulator, only the downwash refitted). No new simulation. Prints the tables used in the doc."""
import json

import matplotlib.lines as ml
import numpy as np

import common as K

plt = K.style()
plt.rcParams.update({'savefig.dpi': 180, 'font.size': 11.5, 'axes.titleweight': 'bold', 'axes.titlesize': 11.5, 'axes.edgecolor': '#555', 'grid.color': '#bbb',
                     'axes.labelcolor': '#222', 'xtick.color': '#444', 'ytick.color': '#444', 'legend.frameon': False})
INK, MUTE, REAL, SIMC = '#222', '#777', '#fde9d9', '#dbe9fb'
N = json.load(open(K.OUT / 'numbers.json'))
KD79 = K.S1GAP / 'experiments/desk_s1_gap/results/kd79/dry'
REP = {s: json.load(open(KD79 / s / 'round_1/report.json')) for s in K.CTRLS}
ORDER = ['S0', 'S2', 'S1', 'S3']

# ============================================================================================ 1. loop diagram
fig, ax = plt.subplots(figsize=(12, 4.9)); ax.axis('off'); ax.set_xlim(0, 12); ax.set_ylim(0, 4.9)
def box(x, y, w, h, num, title, lines, col):
    ax.add_patch(plt.Rectangle((x + 0.04, y - 0.04), w, h, fc='#00000018', ec='none', zorder=1))
    ax.add_patch(plt.Rectangle((x, y), w, h, fc=col, ec='#444', lw=1.3, zorder=2))
    ax.add_patch(plt.Circle((x + 0.3, y + h - 0.3), 0.19, fc='#444', ec='none', zorder=3)); ax.text(x + 0.3, y + h - 0.31, num, ha='center', va='center', color='white', fontsize=10.5, fontweight='bold', zorder=4)
    ax.text(x + 0.6, y + h - 0.3, title, ha='left', va='center', fontsize=11.5, fontweight='bold', color=INK, zorder=3)
    ax.text(x + w / 2, y + (h - 0.55) / 2, lines, ha='center', va='center', fontsize=9.6, color=INK, zorder=3, linespacing=1.35)
def arrow(x0, y0, x1, y1, txt=None, dx=0, dy=0.12, ha='center'):
    ax.annotate('', xy=(x1, y1), xytext=(x0, y0), arrowprops=dict(arrowstyle='-|>', lw=1.8, color='#444', mutation_scale=16), zorder=1)
    if txt:
        ax.text((x0 + x1) / 2 + dx, (y0 + y1) / 2 + dy, txt, ha=ha, va='bottom', fontsize=9.3, color=MUTE, style='italic')
box(0.2, 2.75, 3.2, 1.9, '1', 'Real flights', '5 scenarios with the current gains θ\nrecorded on the drone', REAL)
box(4.4, 2.75, 3.2, 1.9, '2', 'Simulator fit: change β', 'gains θ stay fixed\nchange the simulator parameters β until\nthe simulated flight matches the real one', SIMC)
box(8.6, 2.75, 3.2, 1.9, '3', 'Gain tuning: change θ', 'simulator β stays fixed\nchange the gains θ until the tracking\nerror in the simulator is smallest', SIMC)
box(8.6, 0.3, 3.2, 1.65, '4', 'Safety check', 'each gain changes at most ±10 %\nthe new gains fly in the simulator first', SIMC)
box(4.4, 0.3, 3.2, 1.65, '5', 'New gains on the drone', 'write the gains to the drone\nand read them back', REAL)
arrow(3.4, 3.7, 4.4, 3.7, 'flight logs'); arrow(7.6, 3.7, 8.6, 3.7, 'fitted β'); arrow(10.2, 2.75, 10.2, 1.95, 'new θ', dx=0.15, dy=-0.12, ha='left'); arrow(8.6, 1.12, 7.6, 1.12)
arrow(4.4, 1.12, 1.8, 1.12, 'next round'); arrow(1.8, 1.12, 1.8, 2.75)
ax.add_patch(plt.Rectangle((0.2, 0.3), 0.32, 0.24, fc=REAL, ec='#444')); ax.text(0.62, 0.42, 'on the real drone', va='center', fontsize=9.5)
ax.add_patch(plt.Rectangle((0.2, 0.68), 0.32, 0.24, fc=SIMC, ec='#444')); ax.text(0.62, 0.80, 'on the PC, in the simulator', va='center', fontsize=9.5)
K.save(fig, 'loop_beta_theta.png')

# ============================================================================================ 2. the simulator fit (beta)
fig, axs = plt.subplots(1, 2, figsize=(12, 4.2), gridspec_kw=dict(width_ratios=[1.15, 1]))
ax = axs[0]; x = np.arange(4)
j0 = [REP[s]['fit']['J0'] for s in ORDER]; j1 = [REP[s]['fit']['J_best'] for s in ORDER]
ax.bar(x - 0.2, j0, 0.38, color='#c9c9c9', label='before the fit'); bars = ax.bar(x + 0.2, j1, 0.38, color=[K.C[s] for s in ORDER], label='after the fit')
for i, s in enumerate(ORDER):
    ax.text(i - 0.2, j0[i] + 0.1, '%.2f' % j0[i], ha='center', fontsize=9.5, color=MUTE); ax.text(i + 0.2, j1[i] + 0.1, '%.2f' % j1[i], ha='center', fontsize=9.5, color=INK, fontweight='bold')
    ax.text(i, max(j0[i], j1[i]) + 0.62, '%+.0f %%' % (100 * (j1[i] / j0[i] - 1)), ha='center', fontsize=11, color=INK, fontweight='bold')
ax.set_xticks(x); ax.set_xticklabels([K.NAME[s].replace(' + ', '\n+ ') for s in ORDER]); ax.set_ylim(0, 7.6); ax.set_ylabel('difference simulator − real flight (fit error)')
ax.set_title('The fit brings the simulator closer to the real flights'); ax.grid(axis='x', visible=False)
ax.legend(handles=[plt.Rectangle((0, 0), 1, 1, fc='#c9c9c9'), plt.Rectangle((0, 0), 1, 1, fc='#555')], labels=['before the fit', 'after the fit (controller colour)'], loc='upper right', fontsize=9.5)
ax = axs[1]
ax.axvspan(0.999, 1.001, color='#444'); ax.axvline(1.0, color='#444', lw=1.5)
for i, s in enumerate(ORDER):
    psi = REP[s]['psi_after_fit']; f, tq = float(np.exp(psi[2])), float(np.exp(psi[3])); y = 3 - i
    ax.plot([1, f], [y + 0.14, y + 0.14], color=K.C[s], lw=2.5); ax.plot(f, y + 0.14, 'o', ms=10, color=K.C[s]); ax.text(f + (0.03 if f > 1 else -0.03), y + 0.14, '× %.2f' % f, va='center', ha='left' if f > 1 else 'right', fontsize=10)
    ax.plot([1, tq], [y - 0.14, y - 0.14], color=K.C[s], lw=2.5, alpha=0.55); ax.plot(tq, y - 0.14, 's', ms=9, color=K.C[s], mfc='white', mew=2); ax.text(tq + (0.03 if tq > 1 else -0.03), y - 0.14, '× %.2f' % tq, va='center', ha='left' if tq > 1 else 'right', fontsize=10)
ax.set_yticks(range(4)); ax.set_yticklabels([K.NAME[s] for s in ORDER[::-1]]); ax.set_xlim(0.45, 1.5); ax.set_ylim(-0.6, 3.6); ax.set_xlabel('fitted value / start value   (1.0 = unchanged)')
ax.set_title('The two fitted numbers β'); ax.grid(axis='y', visible=False)
ax.legend(handles=[ml.Line2D([], [], marker='o', ls='', color='#555', ms=9, label='downwash force'), ml.Line2D([], [], marker='s', ls='', color='#555', mfc='white', mew=2, ms=8, label='downwash torque')], loc='lower right', fontsize=9.5)
fig.tight_layout(w_pad=3); K.save(fig, 'fit_beta.png')

# ============================================================================================ 4. simulator against all real flights
kd = [r for r in N['kd_cells'] if not r['real_flag']]
fig, axs = plt.subplots(1, 2, figsize=(13, 5.0), gridspec_kw=dict(width_ratios=[1, 1.25]))
ax = axs[0]
ax.fill_between([1, 30], [0.8, 24], [1.2, 36], color='#e9e9e9', lw=0, zorder=0); ax.plot([1, 30], [1, 30], color='#444', lw=1.3, zorder=1)
for r in kd:
    ax.plot(r['real_rms'], r['sim_rms'], 'o', ms=6.5, color=K.C[r['ctrl']], mec='white', mew=0.8, alpha=0.9, zorder=2)
ax.set_xscale('log'); ax.set_yscale('log'); ax.set_xlim(1.5, 25); ax.set_ylim(1.5, 25)
for f, l in ((ax.set_xticks, ax.set_xticklabels), (ax.set_yticks, ax.set_yticklabels)):
    f([2, 3, 5, 10, 20]); l(['2', '3', '5', '10', '20'])
ax.minorticks_off()
ax.text(2.0, 17, 'simulator too high', fontsize=10, color=MUTE, style='italic'); ax.text(11.5, 6.3, 'simulator too low', fontsize=10, color=MUTE, style='italic'); ax.text(13.5, 11.2, 'equal', rotation=45, fontsize=9.5, color='#444', ha='center', va='center')
nin = sum(0.8 <= r['sim_rms'] / r['real_rms'] <= 1.2 for r in kd)
ax.set_xlabel('tracking error of the real flight, cm'); ax.set_ylabel('tracking error in the simulator, cm'); ax.set_title('Each dot = one real flight, simulated with the same gains')
ax.legend(handles=[ml.Line2D([], [], marker='o', ls='', color=K.C[s], ms=8, label=K.NAME[s]) for s in ORDER] + [plt.Rectangle((0, 0), 1, 1, fc='#e9e9e9', label='within ±20 %%: %d of %d flights' % (nin, len(kd)))], fontsize=9.5, loc='lower right')
ax = axs[1]
M = np.array([[np.median([r['sim_rms'] / r['real_rms'] for r in kd if r['ctrl'] == s and r['scen'] == sc]) for sc in K.SCEN] + [np.median([r['sim_rms'] / r['real_rms'] for r in kd if r['ctrl'] == s])] for s in ORDER])
from matplotlib.colors import LinearSegmentedColormap, TwoSlopeNorm
cmap = LinearSegmentedColormap.from_list('dv', ['#3b6fb6', '#f2f2f2', '#c8553d']); ax.imshow(np.log(M), cmap=cmap, norm=TwoSlopeNorm(0, np.log(0.5), np.log(2.3)), aspect='auto')
for i in range(4):
    for j in range(6):
        ax.text(j, i, '%.2f' % M[i, j], ha='center', va='center', fontsize=12, color='white' if (M[i, j] > 1.7 or M[i, j] < 0.6) else INK, fontweight='bold' if j == 5 else 'normal')
ax.set_xticks(range(6)); ax.set_xticklabels(K.SCEN + ['all']); ax.set_yticks(range(4)); ax.set_yticklabels([K.NAME[s].replace(' + ', '\n+ ') for s in ORDER]); ax.grid(False)
ax.axvline(4.5, color='white', lw=4); ax.tick_params(length=0); [sp.set_visible(False) for sp in ax.spines.values()]
ax.set_title('Simulator / real tracking error, median (1.00 = equal)'); ax.set_xlabel('grey = equal      red = simulator too high      blue = simulator too low')
fig.tight_layout(w_pad=3); K.save(fig, 'sim_accuracy.png')
print('within 20 %%: %d of %d' % (nin, len(kd))); print(np.round(M, 2))

# ============================================================================================ 5. the first tuning step (theta)
GL = [('Pxy', 'position P  xy'), ('Pz', 'position P  z'), ('Dxy', 'position D  xy'), ('Dz', 'position D  z'), ('Iz', 'position I  z'), ('KRxy', 'attitude P  xy'), ('KRz', 'attitude P  z'), ('KIxy', 'attitude I  xy'), ('Kwxy', 'rate P  xy'), ('Kwz', 'rate P  z')]
fig, axs = plt.subplots(1, 5, figsize=(14, 4.6), gridspec_kw=dict(width_ratios=[1, 1, 1, 1, 1.25]), sharey=False)
for ax, s in zip(axs[:4], ORDER):
    f = REP[s]['theta_factors_next']; y = np.arange(10)[::-1]
    ax.axvspan(-10, 10, color='#efefef', lw=0, zorder=0); ax.axvline(0, color='#444', lw=1.2, zorder=1)
    for yy, (k, lab) in zip(y, GL):
        v = 100 * (f[k] - 1); lim = abs(abs(v) - 10) < 0.05
        ax.barh(yy, v, 0.62, color=K.C[s], alpha=1.0 if lim else 0.55, zorder=2)
        if lim:
            ax.text(v / 2, yy, '%+.0f %%' % v, va='center', ha='center', fontsize=9, color='white', fontweight='bold', zorder=3)
        else:
            ax.text(v + (0.8 if v >= 0 else -0.8), yy, '%+.0f %%' % v, va='center', ha='left' if v >= 0 else 'right', fontsize=9, color=INK)
    ax.set_xlim(-14, 14); ax.set_xticks([-10, 0, 10]); ax.set_xticklabels(['−10 %', '0', '+10 %']); ax.set_ylim(-0.6, 9.6); ax.grid(False); ax.set_title(K.NAME[s], fontsize=11)
    ax.set_yticks(y); ax.set_yticklabels([lab for _, lab in GL] if s == ORDER[0] else [''] * 10); ax.tick_params(axis='y', length=0)
    for yy in (4.5, 1.5):
        ax.axhline(yy, color='white', lw=3, zorder=1)
ax = axs[4]
for i, s in enumerate(ORDER):
    pv = REP[s]['preview']['mean_rms_cm']; y = 3 - i
    ax.barh(y + 0.19, pv['best'], 0.34, color='#c9c9c9'); ax.barh(y - 0.19, pv['new'], 0.34, color=K.C[s])
    ax.text(pv['best'] + 0.15, y + 0.19, '%.2f' % pv['best'], va='center', fontsize=9.5, color=MUTE); ax.text(pv['new'] + 0.15, y - 0.19, '%.2f  (%+.0f %%)' % (pv['new'], 100 * (pv['new'] / pv['best'] - 1)), va='center', fontsize=9.5, color=INK, fontweight='bold')
ax.set_xlim(0, 13); ax.set_ylim(-0.7, 4.35); ax.set_yticks(range(4)); ax.set_yticklabels([x_.split(' ')[0] for x_ in ORDER[::-1]]); ax.tick_params(axis='y', length=0); ax.set_xlabel('tracking error in the simulator, cm'); ax.set_title('Expected effect', fontsize=11); ax.grid(axis='y', visible=False)
ax.legend(handles=[plt.Rectangle((0, 0), 1, 1, fc='#c9c9c9'), plt.Rectangle((0, 0), 1, 1, fc='#555')], labels=['old gains', 'new gains'], fontsize=9.5, loc='upper right', ncol=2)
fig.suptitle('First tuning step: how much each gain changes (grey band = allowed ±10 %, full colour = at the limit)', fontsize=12.5, fontweight='bold', y=1.02)
fig.tight_layout(w_pad=1.2); K.save(fig, 'gain_step.png')

# ============================================================================================ tables
print('\nfit: ' + '; '.join('%s %.2f -> %.2f, force x%.2f, torque x%.2f' % (s, REP[s]['fit']['J0'], REP[s]['fit']['J_best'], np.exp(REP[s]['psi_after_fit'][2]), np.exp(REP[s]['psi_after_fit'][3])) for s in ORDER))
print('step: ' + '; '.join('%s %.2f -> %.2f' % (s, REP[s]['preview']['mean_rms_cm']['best'], REP[s]['preview']['mean_rms_cm']['new']) for s in ORDER))

# ============================================================================================ 6. gallery: real flight and simulator, 2 controllers x 5 scenarios (s0_replay_gallery.py)
G = np.load(K.OUT / 'replay_gallery.npz')
VIEW = [('FIG8', 'top', 'Figure 8, from above'), ('CIRCLE', 'top', 'Circle, from above'), ('A8', 'z', 'A8 swap: height'), ('A4', 'z', 'A4 offset line: height'), ('A1', 'z', 'A1 hold: height')]
fig, axs = plt.subplots(2, 5, figsize=(17, 7.2))
gal = {}
for i, s in enumerate(('S0', 'S1')):
    for j, (sc, view, ttl) in enumerate(VIEW):
        ax = axs[i, j]; g = K.ingest(K.MERGED / ('rounds_v21/%s/round_1/%s.csv' % (s, sc)), sc, None if sc in ('A1', 'A8') else -90.0); tr = g['trace']; ref = g['ref']
        m = (tr[:, 0] > 0) & (tr[:, 0] <= ref.scenario_s); ts = G['%s_%s_t' % (s, sc)]; ps = G['%s_%s_pos' % (s, sc)]; ms = (ts > 0) & (ts <= ref.scenario_s); mr = (ref.time_s > 0) & (ref.time_s <= ref.scenario_s)
        er = 100 * np.linalg.norm(tr[m, 1:4] - np.stack([np.interp(tr[m, 0], ref.time_s, ref.pos[:, k]) for k in range(3)], 1), axis=1)[tr[m, 0] > 2]
        es = 100 * np.linalg.norm(ps[ms] - np.stack([np.interp(ts[ms], ref.time_s, ref.pos[:, k]) for k in range(3)], 1), axis=1)[ts[ms] > 2]
        rr, rs = float(np.sqrt(np.mean(er ** 2))), float(np.sqrt(np.mean(es ** 2))); gal['%s_%s' % (s, sc)] = (rr, rs)
        if view == 'top':
            ax.plot(100 * ref.pos[mr, 0], 100 * ref.pos[mr, 1], color='#c4c4c4', lw=7, solid_capstyle='round', label='commanded'); ax.plot(100 * tr[m, 1], 100 * tr[m, 2], color=INK, lw=1.7, label='real flight'); ax.plot(100 * ps[ms, 0], 100 * ps[ms, 1], color=K.C[s], lw=1.7, label='simulator')
            ax.set_aspect('equal', adjustable='datalim'); ax.margins(0.08, 0.3 if sc == 'FIG8' else 0.08); ax.set_xlabel('x, cm'); ax.set_ylabel('y, cm')
        else:
            ax.plot(ref.time_s[mr], 100 * ref.pos[mr, 2], color='#c4c4c4', lw=7, solid_capstyle='round', label='commanded'); ax.plot(tr[m, 0], 100 * tr[m, 3], color=INK, lw=1.7, label='real flight'); ax.plot(ts[ms], 100 * ps[ms, 2], color=K.C[s], lw=1.7, label='simulator')
            ax.set_xlabel('time, s'); ax.set_ylabel('height, cm'); lo = min(100 * tr[m, 3].min(), 100 * ps[ms, 2].min()); hi = max(100 * tr[m, 3].max(), 100 * ps[ms, 2].max(), 100 * ref.pos[mr, 2].max()); ax.set_ylim(lo - 0.12 * (hi - lo) - 1, hi + 0.55 * (hi - lo) + 1)
        ax.set_title(ttl, fontsize=11)
        tx, ty, ha_ = (0.5, 0.56, 'center') if sc == 'CIRCLE' else (0.03, 0.97, 'left')
        ax.text(tx, ty, 'real %.1f cm' % rr, transform=ax.transAxes, va='top', ha=ha_, fontsize=10, color=INK, fontweight='bold', bbox=dict(fc='white', ec='none', alpha=0.8, pad=1.5))
        ax.text(tx, ty - 0.085, 'simulator %.1f cm' % rs, transform=ax.transAxes, va='top', ha=ha_, fontsize=10, color=K.C[s], fontweight='bold', bbox=dict(fc='white', ec='none', alpha=0.8, pad=1.5))
    fig.text(0.006, 0.74 - 0.47 * i, K.NAME[s], rotation=90, va='center', ha='left', fontsize=13, fontweight='bold', color=K.C[s])
fig.suptitle('The same flights on the real drone and in the simulator, same gains. Numbers = tracking error (3-D RMS).', fontsize=13, fontweight='bold', y=1.0)
fig.legend(handles=[ml.Line2D([], [], color='#c4c4c4', lw=7, label='commanded path'), ml.Line2D([], [], color=INK, lw=2, label='real flight (uSD log)'), ml.Line2D([], [], color=K.C['S0'], lw=2, label='simulator, S0'), ml.Line2D([], [], color=K.C['S1'], lw=2, label='simulator, S1')], loc='lower center', ncol=4, fontsize=11, bbox_to_anchor=(0.5, -0.005))
fig.tight_layout(rect=(0.02, 0.045, 1, 0.98), w_pad=1.6, h_pad=2.0); K.save(fig, 'sim_gallery.png')
print('gallery real / simulator cm: ' + '; '.join('%s %.1f / %.1f' % (k, a, b) for k, (a, b) in gal.items()))

# ============================================================================================ 7. two-drone scenarios: both drones, real and simulated bottom drone
import usd_ingest as UI
fig, axs = plt.subplots(2, 3, figsize=(15, 8.2))
TOPC = '#8a8a8a'
for i, s in enumerate(('S0', 'S1')):
    for j, (sc, ttl) in enumerate((('A8', 'A8 swap, seen from the side'), ('A4', 'A4 offset line, seen from the side'), ('A1', 'A1 hold, height over time'))):
        ax = axs[i, j]; g = UI.ingest_flight(K.MERGED / ('rounds_v21/%s/round_1/%s.csv' % (s, sc)), sc, K.cell_of(sc), top_from_log=True, rotate_deg=None if sc in ('A1', 'A8') else -90.0); tr = g['trace']; ref = g['ref']
        m = (tr[:, 0] > 0) & (tr[:, 0] <= ref.scenario_s); mr = (ref.time_s > 0) & (ref.time_s <= ref.scenario_s); ts = G['%s_%s_t' % (s, sc)]; ps = G['%s_%s_pos' % (s, sc)]; ms = (ts > 0) & (ts <= ref.scenario_s)
        rr, rs = gal['%s_%s' % (s, sc)]
        if sc == 'A1':
            ax.plot(ref.time_s[mr], 100 * ref.top_pos[mr, 2], color=TOPC, lw=2.2, label='top drone, real')
            ax.plot(ref.time_s[mr], 100 * ref.pos[mr, 2], color='#c4c4c4', lw=7, solid_capstyle='round', label='bottom drone, commanded'); ax.plot(tr[m, 0], 100 * tr[m, 3], color=INK, lw=1.8, label='bottom drone, real'); ax.plot(ts[ms], 100 * ps[ms, 2], color=K.C[s], lw=1.8, label='bottom drone, simulator')
            ax.set_xlabel('time, s')
        else:
            a = int(np.argmax(np.ptp(ref.pos[mr, :2], axis=0))); lab = 'xy'[a]
            ax.plot(100 * ref.top_pos[mr, a], 100 * ref.top_pos[mr, 2], color=TOPC, lw=2.2); ax.plot(100 * ref.top_pos[mr, a][-1], 100 * ref.top_pos[mr, 2][-1], 'o', ms=11, color=TOPC)
            ax.plot(100 * ref.pos[mr, a], 100 * ref.pos[mr, 2], color='#c4c4c4', lw=7, solid_capstyle='round'); ax.plot(100 * tr[m, 1 + a], 100 * tr[m, 3], color=INK, lw=1.5); ax.plot(100 * ps[ms, a], 100 * ps[ms, 2], color=K.C[s], lw=1.5)
            ax.set_xlabel('%s position, cm' % lab)
            ax.annotate('top drone', xy=(100 * ref.top_pos[mr, a].mean(), 100 * ref.top_pos[mr, 2].mean()), xytext=(0, 9), textcoords='offset points', ha='center', fontsize=10, color=TOPC, fontweight='bold')
            ax.annotate('bottom drone', xy=(100 * ref.pos[mr, a].mean(), 100 * ref.pos[mr, 2].mean()), xytext=(0, 9), textcoords='offset points', ha='center', fontsize=10, color=MUTE, fontweight='bold')
        ax.set_ylabel('height, cm'); ax.set_ylim(15, 118); ax.set_title(ttl, fontsize=11.5)
        ax.text(0.03, 0.06, 'tracking error: real %.1f cm, simulator %.1f cm' % (rr, rs), transform=ax.transAxes, fontsize=9.5, color=INK, fontweight='bold', bbox=dict(fc='white', ec='none', alpha=0.85, pad=2))
    fig.text(0.006, 0.74 - 0.455 * i, K.NAME[s], rotation=90, va='center', ha='left', fontsize=13, fontweight='bold', color=K.C[s])
fig.legend(handles=[ml.Line2D([], [], color=TOPC, lw=2.2, marker='o', ms=8, label='top drone, real flight'), ml.Line2D([], [], color='#c4c4c4', lw=7, label='bottom drone, commanded'), ml.Line2D([], [], color=INK, lw=2, label='bottom drone, real flight'),
                    ml.Line2D([], [], color=K.C['S0'], lw=2, label='bottom drone, simulator (S0)'), ml.Line2D([], [], color=K.C['S1'], lw=2, label='bottom drone, simulator (S1)')], loc='lower center', ncol=5, fontsize=10.5, bbox_to_anchor=(0.5, -0.005))
fig.suptitle('Two-drone scenarios: the bottom drone flies through the downwash of the top drone', fontsize=13, fontweight='bold', y=1.0)
fig.tight_layout(rect=(0.02, 0.045, 1, 0.98), w_pad=1.8, h_pad=2.2); K.save(fig, 'sim_two_drones.png')
