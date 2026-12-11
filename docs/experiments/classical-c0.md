# Classical C0 — 2026-11-27 (#114 / PR #115)

## Reproduction status
SIMBICON-inspired primitives, independent implementation from the published idea; **not** a calibrated reproduction. Original paper: https://www.microsoft.com/en-us/research/publication/simbicon-simple-biped-locomotion-control/ . GENBICON and Cartwheel sources remain indexed in #114; upstream demo and licensing audit still pending. No new ML, external root forces or changes to existing production controllers.

## C0a baseline
Commit 37eae0dbc08ab3167b516c285695bdc079d7cc53; [CI run](https://github.com/Jonamarti/humanoid-physics-lab/actions/runs/46061048878). 710 tests pass, 9 skipped, 3 todo. Identical repeat standing recordings, no root torque, limits respected. Reduced body: 75 kg, 10 controlled hinge DOFs, rigid trunk and feet, 500 Hz, 3 s. This is not a natural humanoid rig.

|Mode|First fall s|Steps|Forward displacement m|Min pelvis m|Max trunk tilt deg|Final COM speed m/s|Loaded foot center drift m|
|---|---:|---:|---:|---:|---:|---:|---:|
|passive|0.650|0|-0.499|0.104|92.76|0.000083|0.0118|
|stand|none within 3 s|0|-0.634|0.455|39.98|2.549|0.0952|
|walk|1.798|0|-0.037|0.141|100.65|0.000104|0.1497|

Standing fails physically despite no fall threshold crossing; walk times out and falls. Loaded center drift is **not material slip** (rotation changes marker position). No claim of naturalness. Full traces not uploaded by CI yet.

## C0b hypothesis
Same model, timestep, initial state and torque bounds; new balance mode only. C0a stand mode remains unchanged for paired evaluation. Add fixed initial COM reference, LIPM-derived desired CoP, bounded ankle torque only when contact is loaded, symmetric hip reaction in bilateral stance. Nominal weight distribution avoids impact-force noise. This combines changes as a single contact-aware standing policy; if it improves, ablate hip symmetry and ankle feedback separately. Not general whole-body control; gains are initial hypotheses. No parameter sweep. Report all four modes in CI. Compare final COM speed, pelvis height, tilt, drift and first fall. C1 acceptance remains 60 s plus other #114 criteria, not merely passing 3 s.

Next: inspect CI metrics, preserve negative results, generate actual replay files and video from recorded states. GitHub Pages deploys main only; draft PR stays isolated. No workflow changes or automatic merge authorized.

## 2026-12-11 update — mirrored unilateral lift qualified (same branch, PR #115)

Baseline at 77ac4da (measured locally, `HPL_REFERENCE=1`): standing 60 s and both
bilateral shifts already passed their gates, but both lifts stopped at 6.50 s with
`measured swing unload not qualified` (`liftAttempted=false`). Trace diagnosis:
lateral COM settled at 0.1010 m against the 0.115 m reference (14 mm steady-state
shortfall of the weighted least-squares tradeoff against the 22 joint-posture tasks),
leaving a measured 35 N (5.6 % BW) on the swing foot, just above the 5 % unload gate.

Three changes, applied one at a time and each measured before keeping (no gate,
threshold, torque bound, timestep or contact was relaxed; no root/contact force, weld
or state rewrite was added):

1. Lateral COM task weight 25 → 250 (X/Z unchanged). Steady-state COM error fell to
   ~2–4 mm, support reached 94.8 % BW in shifts and the measured unload gate passed
   (1.30 s ≥ 0.25 s) on both sides.
2. Sagittal two-link IK swing reference: during lift/lower, the swing hip-pitch, knee
   and ankle-pitch posture targets are replaced by IK targets for the existing
   Cartesian foot target (flat sole), pelvis pitch compensated; roll/yaw and all
   stance tasks unchanged. The Cartesian-only task plateaued at 6.3 mm clearance
   (near-straight-leg vertical lever ~0.05 m/rad vs ~0.29 m/rad in X); IK reaches
   42 mm measured clearance on both sides.
3. Root-orientation task weight 8 → 40 and angular-rate gain 10 → 40. Single support
   showed a growing ~1 Hz pelvis-pitch oscillation (peak 12° in single support, roll
   only 2.6°); the combination settles pitch to 0.4° peak in single support.

Rejected experiments, preserved as negative results: swing Cartesian weight ×10
(clearance 10.2 mm, late solver rejection), removing swing hip/knee posture tasks
(3.9 mm, worse — null-space drift), swing-Z weight 2500 (10.8 mm, late rejection),
root weight 40 alone (pitch still 12°), root Kd 40 with weight 8 (unilateral passed
but the return was rejected at 12.99 s). Only the combination above qualified.

Final measured gate (`tests/manual/classicalWbc.test.ts`, all updates accepted):

|Mode|Duration|Stop|Max tilt°|Min pelvis m|COM disp. m|Final COM speed|Qualified|
|---|---:|---|---:|---:|---:|---:|---|
|standing|60 s|duration|0.03|0.949|0.0008|0.0000|hard gate ✓|
|shift-left/right|6 s|duration|0.90|0.945|0.0815|0.0005|✓ both (support 94.8 % BW, shift 1.5 s, recenter 0.5 s)|
|lift-left/right|14 s|duration|2.13|0.940|0.1125|0.0012|✓ both (unload 1.30 s, unilateral 2.50 s, clearance 42 mm, touchdown, recenter 0.5 s, material travel 2.9 mm, penetration 3.3 mm)|

Shift and lift qualification are now hard expectations in the test (previously
diagnostic-only logging); thresholds are unchanged. Local verification 2026-12-11
(Windows, node v23.7.0): typecheck ✓, eslint on `src`+`tests` ✓ (a full-tree local
lint also sweeps untracked nested worktrees under `work/` and `.claude/`; CI on a
clean checkout is authoritative), full suite 747 passed / 23 skipped / 3 todo,
build ✓. Scope unchanged: reduced reference model, 100 Hz WBC feedback over the
4000 Hz native solver; standing endurance and mirrored unilateral lift now qualify
on this branch, walking/stepping is still open under #114. A results page with the
same numbers is at `docs/experiments/classical-c0-results.html`.
