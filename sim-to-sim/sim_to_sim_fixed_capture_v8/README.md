# Fixed Capture V8 — depth-controlled marker diagnostic
V7 verified session-layer geometry for red pregrasp and red approach, but marker ON/OFF failed at red approach left. V8 retains the bridge and all geometry, zero-tick, and RGB gates. It tries the original 0.25 m marker depth and nearer clip-safe depths with independent clean/ON/OFF captures. Occlusion is a hypothesis, not a proven root cause. All attempts are logged; no failed marker gate is bypassed. This proves image response to a marker, not independently the rendered robot pose. No original model, controller, or dynamics changes. Actual Isaac runtime untested.

Run `bash sim_to_sim_fixed_capture_v8/run.sh` in the existing workspace. Output: `reports/alignment/fixed_capture_v8_<timestamp>_<pid>.tar.gz`.
