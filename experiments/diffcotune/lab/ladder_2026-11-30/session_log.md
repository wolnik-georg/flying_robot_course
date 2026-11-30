17:27:15 L1 rung t000 CIRCLE cf5 solo: calm (user)
17:31:00 L2 rung t025 CIRCLE cf5 solo: user said 'flew clean, little oscillation a bit' (hover-hold shaking: to be confirmed)
17:31:51 L2 t025 clarified by user: wobble/oscillation in hover AND circle, perhaps slightly more than L1, not sure. Card stop rule applied: t025 = first oscillating rung, ladder stopped, t050/t075 not flown; L5 = repeat t000
17:34:35 Planning agent corrected stop rule: stop ONLY at a clear r2-type oscillation (strong GROWING shake in the hover hold, ~22 deg / 530 deg/s within ~1 s, or the 25 deg / 0.5 s trip). L2-type wobble = continue. Plan: L3 t050, L4 t075, L5 = repeat t025. L2 entry above ('ladder stopped') is superseded.
17:36 L3 rung t050 CIRCLE cf5 solo: user: much worse, wobble/oscillation really bad (17:36:23 radio CSV).
uSD files (card labelled THESIS2, copied byte-verified to experiments/logs/usd_raw/2026-11-30/ladder_thesis0{0,1,2,3}_*.bin, NOT committed), identified by logged omar_KR_x: thesis00 = L1 t000 (KR_x 0.00875), thesis01 = short t025 attempt, 8.1 s hover only, thesis02 = L2 t025 (0.00930), thesis03 = L3 t050 (0.00984). Each file covers ~14.5 s from ~1.5 s before the circle starts (hover hold in the file is only 1.2-1.6 s).
Lab-agent quick look (user order, not the sim agent's analysis): circle window, roll rms / p99 deg, gyro_x rms deg/s: L1 3.25/7.8/39, L2 3.46/8.8/44, L3 17.7/34.2/448. Hover in file: roll rms L1 2.1, L2 1.8, L3 10.8 (max 20 deg, gyro max 414-489 deg/s).
17:42:11 Planning agent: L4 not flown (edge between t025 and t050). Next: L5 = repeat t025; L6 = t038 (KR_x 0.00957) if battery/time allow; stop rule unchanged.
L5 rung t025 (repeat) CIRCLE cf5 solo: user: better than L3, similar to L2, still wobbling, not shaking like L3.
L6 rung t038 CIRCLE cf5 solo: user: seems worse than t025, slightly better than t050.
uSD files L5/L6 (card labelled THESIS1, copied byte-verified to experiments/logs/usd_raw/2026-11-30/ladderB_thesis0{0,1,2}_*.bin, NOT committed), identified by logged omar_KR_x: thesis00 = ground file, drone stationary 14.6 s, KR_x 0.0070 / Kw 0.00115 (power-on defaults, roll rms 0.26), not a flight; thesis01 = L5 t025 (KR_x 0.0092969); thesis02 = L6 t038 (KR_x 0.0095703). (copy_usd_log's runTag line is read from meta.json, not from the file: not usable to identify files.)
Lab-agent quick look (user order; one flight per rung; circle window without landing, p99 = 99th percentile of |x|; hover window in the file is only 1.2-1.6 s):
flight | circle roll rms/p99 deg | pitch rms/p99 | gyro_x rms/p99 deg/s | hover roll rms/max deg | hover gyro_x max
L1 t000 | 3.25/7.8 | 3.68/8.9 | 39/97 | 2.10/6.2 | 115
L2 t025 | 3.46/8.8 | 3.83/8.1 | 44/101 | 1.79/3.4 | 64
L5 t025 repeat | 3.89/10.6 | 4.96/10.8 | 57/130 | 1.12/2.3 | 58
L6 t038 | 3.74/8.2 | 4.80/11.6 | 57/139 | 4.33/7.9 | 161
L3 t050 | 17.73/34.2 | 10.76/29.9 | 448/760 | 10.80/20.0 | 414
