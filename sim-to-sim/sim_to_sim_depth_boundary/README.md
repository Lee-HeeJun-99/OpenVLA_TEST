# Depth boundary diagnostic
Run from sim-to-sim: `bash sim_to_sim_depth_boundary/run.sh`.
Optional first argument: existing static_depth_v2 TAR.GZ path.
Uses the existing MuJoCo Conda environment and archived Isaac depth and state XML. No new Isaac launch, no physics integration, no source modification. Reproduces baseline ray samples before comparing seven predeclared pixel offsets. For baseline errors above 100 mm, measures neighborhood depth matches in both directions at radii 1, 2, 4, 8 pixels. Offsets are diagnostic only, not fitted settings or approval criteria. Output includes JSON, CSV, log and exit code. Archive state XML may depend on the existing absolute asset paths. Actual MuJoCo execution is not validated here.
