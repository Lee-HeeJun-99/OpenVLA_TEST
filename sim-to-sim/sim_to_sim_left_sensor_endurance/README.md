# Left RGB sensor endurance

Run from the existing sim-to-sim directory:

```bash
unzip ~/Downloads/sim_to_sim_left_sensor_endurance.zip
bash sim_to_sim_left_sensor_endurance/run.sh
```

Optional argument: exact path to the original `prephysics_followup_20261206_141231_132248.tar.gz` archive. The script checks its SHA256 and archived source/asset hashes. No package installation, source changes, renderer rebuild, or physics parameter changes. Run without other GPU workloads. Output: `reports/alignment/left_sensor_endurance_<timestamp>_<pid>.tar.gz`.

## Scope

- Sequential 30-minute wall-clock windows, one per engine (plus startup and independent checks). 18,000 target RGB samples per engine, 10Hz sensor, 60Hz simulated physics. Stop on 30-minute limit instead of silently catching up indefinitely. Incomplete frames or errors are retained as failures. No frame replacement or skipping to hide misses.
- Isaac: reuse the prior zero-delay experience, original Left Camera and 4-degree diagnostic command, per-tick coded marker and blind detector. Capture at six-tick intervals. Measure scheduled sample-tick start to RGB completion including lateness; marker analysis overhead separately recorded and affects subsequent scheduling. No exact GPU exposure timestamp claim. Marker is diagnostic-only, in session layer. 
- MuJoCo: reuse archived tint model, original persistent Filament renderer and archived moving-case control commands repeated cyclically; actually execute six mj_step calls per frame, without periodic state resets. This is a timing stress test, not matched robot motion or a controller performance test. Measure dispatch-to-RGB including six physics calls; six known reference images before run and 31 sampled independent same-state renders after run check freshness. Identical consecutive images alone do not establish stale capture. No per-frame independent exposure proof. Physics warnings recorded separately.
- Full per-frame JSONL, hashes, timing, and sampled images/states; GPU telemetry if nvidia-smi available. The 100 ms deadline and 1 ms simulation-clock tolerance, 5 px marker maximum and 3 px RMSE gates are diagnostic criteria. Earlier 100-frame and 1800-frame evidence remains valid in its scope. Output gate is diagnostic, not automatic final environment approval.
- Real GPU runtime not tested in authoring environment. In particular the long-run Isaac 60Hz update cost, installed scipy availability, MuJoCo reference image exactness under the reused renderer, and long-run physics stability remain unverified. If they fail, upload the result rather than changing settings. No VLA, depth, right camera analysis, physics tuning, or controller tuning.
