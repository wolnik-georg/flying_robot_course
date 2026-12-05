"""USER DECISION 2026-12-03 (final): the crash tilt limit is identical for all controllers, 70 deg for FBL as for S0-S3 (real flights: usd_ingest; simulated flights: frsim episode, model, preview, loop_lib).
simulator/frsim/config.py is the frozen KD file and is NOT edited (CRASH_TILT_DEG = {'tree': 70.0, 'fbl': 45.0} there). Instead this module sets config.CRASH_TILT_DEG['fbl'] = config.CRASH_TILT_DEG['tree'] in-process.
Import it (`import crash_limit`) after the sys.path set-up and before any episode runs; every lab_fbl module that can run in a spawned worker (loop_lib, usd_ingest, fbl_model, preview, round, session, preflight) imports it, because a spawned worker re-imports frsim and does NOT inherit a runtime change of a module dict."""
import reference  # noqa  (puts simulator/ on sys.path; a frsim already imported from F4_SIM stays the same module)
from frsim import config
config.CRASH_TILT_DEG['fbl'] = config.CRASH_TILT_DEG['tree']
assert config.CRASH_TILT_DEG['fbl'] == config.CRASH_TILT_DEG['tree'] == 70.0, config.CRASH_TILT_DEG
