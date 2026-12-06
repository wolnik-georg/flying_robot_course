# lab_fbl: self-contained FBL lab bundle (prepared 2 Dec 2026 by the lab agent; nothing flown, flashed or pushed)

Purpose: everything Block 2 of `FBL_TESTFLIGHT_CARD.md` (copy of `FBL_TESTFLIGHT_CARD_DRAFT.md`, FBL commit `9ab4c355`) needs, in ONE folder, so it can sit next to the S0-S3 scripts of `feature/auto-tuning` without replacing or changing any file outside `lab_fbl/`.
Source: committed files (`git show HEAD:...`) of branch `feature/diffcotune-fbl` at `9ab4c355`. Destination in a checkout of `feature/auto-tuning`: `experiments/diffcotune/lab_fbl/` (same depth as `experiments/diffcotune/dryrun/`, so `HERE.parent` is still `experiments/diffcotune`).

## 1. Files and the edits made to the copies (all other lines byte-identical to the source)
| bundle file | source on `feature/diffcotune-fbl` | edit |
|---|---|---|
| `round.py` | `experiments/diffcotune/lab/round.py` | +1 line: `sys.path.insert(0, HERE)` and `sys.path.append(../lab)` so this folder's modules win and the unchanged shared `lab/` files are found last |
| `session.py` | `.../lab/session.py` | printed commands: `apply_gains_fbl.py` path -> `lab_fbl/`; default root -> `experiments/diffcotune/lab_fbl`; the prime line now prints `session_helpers/fbl_prime_v2b.py prime --uri <uri> --fragment <fragment>` (the source printed `fbl_prime_controller.py`, which fails on this image at `ctrlFbl.z_on`) |
| `preflight.py` | `.../lab/preflight.py` | path order as `round.py`; `fly_file.py` and the lab-script path scan are read from `experiments/diffcotune/lab/` when not in this folder |
| `lab_pool.py`, `preview.py`, `loop_lib.py` | `.../lab/lab_pool.py`, `.../lab/preview.py`, `.../dryrun/loop_lib.py` | `sys.path` order only (this folder first, so the FBL `reference` / `costs` / `usd_ingest` win over the shared ones) |
| `reference.py` | `.../reference.py` | `SIMULATOR` = `parents[3]/'simulator'` (one directory deeper), `CACHE` = `parents[1]/'cache'` |
| `costs.py`, `usd_ingest.py`, `fbl_model.py`, `apply_gains_fbl.py`, `apply_gains_fbl_shim.py`, `FBL_FLASH_CARD.md`, `FBL_LAB_CARD.md` | `.../costs.py`, `.../usd_ingest.py`, `.../fbl_model.py`, `.../fbl/apply_gains_fbl.py`, `.../lab/apply_gains_fbl_shim.py`, `.../lab/FBL_FLASH_CARD.md`, `.../lab/FBL_LAB_CARD.md` | none (byte-identical) |
| `session_helpers/fbl_prime_v2b.py` | `.../lab/session_helpers/fbl_prime_v2b.py` | one `sys.path` line (the unchanged shared `lab/apply_gains.py`) |
| `FBL_TESTFLIGHT_CARD.md` | `.../lab/FBL_TESTFLIGHT_CARD_DRAFT.md` | paths changed to `lab_fbl/` (round.py, preflight.py, session.py, apply_gains_fbl.py, fbl_prime_v2b.py, FBLboth); 3-line header with the dry-test findings; the card's other content unchanged. `FBL_FLASH_CARD.md` and `FBL_LAB_CARD.md` are copied unchanged and still name the old paths inside |
| `FBLboth/round_0/gains.yaml`, `state.json` | written by `round.py --init --controller FBL --variant both` (the bundle's `round.py`, in the scratch checkout, with the same output as the FBL tree's `round.py`: `cmp` identical for both files) | none |

## 2. Shared files the bundle imports without changing them (byte-identical on `origin/feature/auto-tuning` `ebcf16fa` and on `feature/diffcotune-fbl` `9ab4c355`; sha256 checked 2 Dec)
| file | sha256 |
|---|---|
| `experiments/diffcotune/lab/apply_gains.py` | `691fb6741e98f26f422aa9de61a6afd8e022b016aedc0d083bc6ff41b8281715` |
| `experiments/diffcotune/lab/fly_file.py` | `4d86143aa90f1f88c0255369030570f3ecdd96b5bc3e30e2e5fae8937fdac74d` |
| `experiments/diffcotune/lab/flights_template.py` | `1d1a3f674c661e6f76581e0f4db21009d4ecd3cbb3edf6611091edf0a4d1c370` |
| `experiments/diffcotune/ingest.py` | `3ad8ef93520995701f72023f66a334b27def9bc6d17d9f735495c7e0a7c8e5b8` |
| `experiments/diffcotune/s0_model.py` | `b5c25e56ae8513b61be9d13a84704c2af9058ab7fd01135216ae2f2051340ce0` |
| `experiments/diffcotune/s0_torch.py` | `9d7c5d08eb000a6018ecb0ac33acf9fa1e74d5e86d092241550542e373689cab` |
| `experiments/diffcotune/ns2_torch.py` | `2631d399608af92bb4ab8c60290c261c6028cde2c9ad3da234c5d727efc629fb` |
| `flying_drone_stack/tools/lab_check_strategy.py` | `239ef414508e` (prefix; identical on both branches) |
| `flying_drone_stack/tools/fbl_prime_controller.py` | `408f9611882d` (prefix; identical; NOT used on this image) |
Not used from the S0-S3 side and not bundled (only `feature/auto-tuning`): `flying_drone_stack/tools/fbl_bench_check_v2.py`, `usd_fbl_v2_config.txt`, `check_usd_deck.py`, `check_active_controller.py`, `fbl_v2b_candidate.bin` (git-ignored, sha256 `87bd963e8299ff6a4bda7dd190355651df7da4e905d90c505bd4cd663b299be4`).

## 3. What the bundle does NOT contain (needed only by the desk tools, not by the lab-day steps)
`simulator/` (frsim, `_cffirmware`; it is not in `origin/feature/auto-tuning`), `experiments/diffcotune/fbl/fsens_fbl.py`, `ekf_torch.py`, `fbl_model_r33.py`, `lab_pool_r33_fbl.py`, the `dryrun/fbl/` tools, `kd_replay.py`, `fbl_round_adopted.sh`. `round.py` (a round of the desk step) and `preflight.py` therefore run only on a PC that has `simulator/`, a built `crazyflie-firmware` (`_cffirmware`), torch and the other FBL modules (the laptop). The lab-day steps (prime, `apply_gains_fbl.py`, `session.py` printouts, the shipped `FBLboth/round_0/gains.yaml`) need none of them.

## 4. Dry test (scratch checkout of `origin/feature/auto-tuning` `ebcf16fa`, bundle copied in, `simulator/` symlinked from the FBL tree as the test environment only)
| step | command | result |
|---|---|---|
| round_0 | `~/.pyenv/versions/flying_robots/bin/python experiments/diffcotune/lab_fbl/round.py --init --controller FBL --variant both --state-dir experiments/diffcotune/lab_fbl/FBLboth` | initialised; `gains.yaml` and `state.json` byte-identical to the FBL tree's (preset 1: kp_xy 14.0, kv_xy 9.5, ki_xy 12.0, kp_z 11.25, kv_z 5.4, ki_z 12.0; en 1, inner 1, cd 0.55, dw_en 1, nn_en 1) |
| switch print | `python3 experiments/diffcotune/lab_fbl/session.py switch --to FBL --variant both --solo --yaml <copy of study_FBL_stock crazyflies.yaml> --uri radio://0/80/2M/E7E7E7BB02 --fragment experiments/diffcotune/lab_fbl/FBLboth/round_0/gains.yaml` | prints the 6 steps with `lab_fbl/` paths and the v2b prime line (nothing executed). Its last step says "cf_second disabled (solo)" but there is no tool for it: `set_tree_strategy.py` accepts S0-S3 only |
| merge | `python3 experiments/diffcotune/lab_fbl/apply_gains_fbl.py merge --fragment .../round_0/gains.yaml --yaml <copy of study_FBL_stock yaml> --out <file>` | PASS: only the cf5 `ctrlFbl` block changed (6 gains and `dw_en` inserted); `en`, `inner`, `dw_en`, `nn_en` are written as `1.0` (floats) where the branch has `1` |
| prime selftest | `python3 experiments/diffcotune/lab_fbl/session_helpers/fbl_prime_v2b.py selftest` | all names used exist in the `ctrlFbl` group of `~/Desktop/fbl_v2b_firmware` (20 parameters); `z_on` not in the group, `preset` is |
| hardware commands | `fbl_prime_v2b.py prime --help`, `apply_gains_fbl.py readback --help` | usage printed; not run against a drone |
| preflight | `/usr/bin/python3 experiments/diffcotune/lab_fbl/preflight.py --controller FBL --variant both --yaml <copy of study_FBL_stock yaml>` | PREFLIGHT PASSED (14 s); the same in the original FBL tree with the original `preflight.py`. With `~/.pyenv/.../flying_robots/bin/python` both fail at 1a (`_cffirmware`): use `/usr/bin/python3`. Check 8d still compares the 25 Oct image `e3593a6f` and 8e the old 96-variable config: neither checks `fbl_v2b_candidate.bin` or `usd_fbl_v2_config.txt` |
Without `simulator/` (a plain checkout of `origin/feature/auto-tuning`) `round.py` and `preflight.py` stop at `import frsim`.

## 5. Manifest (sha256 of the bundle files; this README is not listed)
| file in `experiments/diffcotune/lab_fbl/` | sha256 |
|---|---|
| `FBL_FLASH_CARD.md` | `f8d1468b3f3e4bd3d6dcebad0435a23994654f26bbd56fd09c3b0a620409de8e` |
| `FBL_LAB_CARD.md` | `6bf27fc273e0bc5f1e3d2795f9310c640ee1bcd8e236d755d85d733d66404414` |
| `FBL_TESTFLIGHT_CARD.md` | `f1a01e0c5a999be9704a7af58dca371a6234f85cde35fa0b96f8249a27056d42` |
| `FBLboth/round_0/gains.yaml` | `22f79a9d6dfa60c253f13be5ec3206388394fff2252d42b60b22cf4c77b61933` |
| `FBLboth/round_0/state.json` | `4a59625cff087b4005a8dbfbc82cf26d9328f10441701caad596aa9610dc5b83` |
| `apply_gains_fbl.py` | `e63abf56108834230b2545461156f8475e529020527991b56bee27c4f30b80ba` |
| `apply_gains_fbl_shim.py` | `3e068017dc7cb3e584db4beb9110d67efdc773580388c49300cbbdfd926464f3` |
| `crash_limit.py` | `563f65635e8ddbb9f24f35927032ff79d080dde48c398a53f3fbdc471ffa3fc8` |
| `costs.py` | `1572dafd3f40c07988b025ae30faea7c84780ec39b41f0bf36888cc2bff33925` |
| `fbl_model.py` | `b8678cbc7c6f4825b20fc8ecae6907e7b7a4535c76ddc085c3437d13af0b52a6` |
| `lab_pool.py` | `4a0b18f6ceefd3dcb887c9e6b65abc3e51eca0f09ab22e9861786b7bc5cfd95e` |
| `loop_lib.py` | `99bc6617ef1323265f1d2d43f6a0503ec4f3d8a59ef82846cb46b45b0ac18e97` |
| `preflight.py` | `b091ecc5e70ee64a96909f7b7447d4bd19b92ee915e6a780808f6a6795475270` |
| `preview.py` | `b0e2228defb1ddfa557adeae09a4fe9be624d60eed98cd30ba8b6f813b3bc638` |
| `reference.py` | `26141f87f1b8711818b70245e72766e412da65ab6126bff0bbca965297b3c3db` |
| `round.py` | `b13fd0e983fe9ef8b34d243136ca60fc444d2dbef3a5acb120ec059c2c8ee62d` |
| `session.py` | `42b51abba1feef42682814534ee1b18201de5ee87be07449364cf39af670946f` |
| `session_helpers/fbl_prime_v2b.py` | `08a7e99c2e54f5718e82617d77edfdef7e213b6d602e1741d53bfa25c69e6972` |
| `usd_ingest.py` | `1455057b41a339de0373fe4eea764a30191f72895e8e66a29765b720434307e5` |

## 6. 3 Dec 2026 (F6): protocol v2.1 'ours21' and crash limit 70 deg
`costs.py`, `loop_lib.py`, `usd_ingest.py`, `round.py`, `preflight.py`, `session.py` ported from the S0-S3 commits 4732958b / d66f76c3 (method ours21: cost position + attitude, fit states p v q w, +-10 % linear step, `--method ours21`); new `crash_limit.py` (user decision: crash tilt 70 deg for FBL as for S0-S3, frozen `simulator/frsim/config.py` untouched); `FBLboth/round_0/state.json` re-initialised with `--method ours21` (`gains.yaml` unchanged). The sha256 table above is updated (13 rows); see `experiments/diffcotune/fbl/report_F6.md`. These files are no longer byte-identical to the shared copies listed in section 1.

## 7. 6 Dec 2026 evening: refit for rom / both (user decision), see `LAB_HANDOVER_2026-12-07.md`
C_D 0.50 (one place: `fbl_model.C_D`; `round.py` and `preflight.py` read it; preflight 8f checks frsim and the simulator firmware against it), new net weights in `fbl_model.NN`, image `fbl_v2b_dshot_usd128_nnr01_candidate.bin` sha256 `460752948c2518ba005e59e984395a77cbb13eccba4fb95a256c0b8cc64fe011` (preflight 8d). The table above is updated for the changed files (6 rows). New files:
| file | sha256 |
|---|---|
| `fbl_session.sh` | `142f1ba02b77f29abd6d36dbd167b826e5ca344f727ce790b35eba476376f21b` |
| `session_helpers/s_prime.py` | `0c38db37de266b5d618215cdb73482b113d23244d6fd46e525c30e9731c8dc86` |
| `FBLrom_cd050/round_0/gains.yaml` | `70ab5fe64349a075733e3b46d06ed580afef70dd91bf754131d753afb8c2ea8f` |
| `FBLrom_cd050/round_0/state.json` | `53e960da5f6d498c4e66ce34351d16d85e527a260de58bb0796d571018d2b0a5` |
| `FBLboth_cd050_nnr01/round_0/gains.yaml` | `9fec52d999af92ce8135a5a4eedbe95078844773bfb0ed593f02ced8988412d0` |
| `FBLboth_cd050_nnr01/round_0/state.json` | `2be9e3a0fc4cc06696863c5351189dd3a5e0edad031a8c1c798d32cc2ce77f18` |
