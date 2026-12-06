# Left RGB light fallback diagnostic
Run from the existing sim-to-sim workspace: `bash sim_to_sim_left_light_controls/run.sh`.
Uses the same archived nine fixed poses, renderer and hashes as the prior left optical test. Adds two positive near-dark controls (both intensities 0.001 and 0.01, diagnostic only) to avoid the zero-total fallback branch. 54 renders, left RGB only. No depth or right image reads, no source edits or rebuild. Full source excerpts are collected to inspect fallback, units and color handling. A near-dark condition is not a calibrated zero-radiance reference. No automatic tuning or gate approval. Actual Ubuntu runtime not tested.
Output: reports/alignment/left_light_controls_<timestamp>_<pid>.tar.gz
