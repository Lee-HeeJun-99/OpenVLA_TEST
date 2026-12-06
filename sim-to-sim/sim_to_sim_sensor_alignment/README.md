# 10 Hz single Left Camera sensor alignment

Run `bash sim_to_sim_sensor_alignment/run_sensor.sh` from the sim-to-sim directory after extracting. Upload the resulting `sensor_alignment_*.tar.gz`. Existing XML, controller gains, materials, lights, and source files are not modified.

- Isaac: original 10 Hz camera Frame RGB, 60 Hz physics, 36-step warm-up then anchor at first fresh frame metadata, 100 captures every six physics steps, 10 s window with last capture at 9.9 s. Record state before/after update, original rendering metadata and marker visibility.
- MuJoCo: use existing environment UV candidate, runtime timestep 1/600 (XML default 1/60), 100 captures every 60 steps, current state rendered after forward. Start from first Isaac captured joint/cube pose, initial joint velocity; object velocities zero, base unchanged. Constant initial joint position target, original compiled controller gains unchanged. Independent dynamics, no Task or trajectory tracking claim.
- Diagnostic magenta sphere is nonphysical (Isaac session layer, MuJoCo render scene only), moves between center and side each capture. It is a coarse freshness check, not a precise exposure clock. Do not use these images for VLA training or native RGB comparison. Both collect 1280×720 RGB PNGs, joint position/velocity, camera and EE transforms, object poses, relative times and hashes.
- Proposed schedule gate: 100 frames each, no missing/duplicate IDs, interval and relative timestamp errors <= 1 ms. Freshness separately checks Isaac frame metadata, consecutive image hashes and center marker classification. No assertion of exact exposure alignment or realtime wall-clock rate.
- Runtime untested; failure logs and partial samples retained in archive. No new dependencies.
