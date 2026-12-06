# PBR capability audit (MuJoCo 3.15.0)
Run `bash sim_to_sim_pbr/run_pbr.sh` from project root. Requires internet access to official GitHub release, curl, existing risk_cf environment, and the previous UV model/snapshot. Downloads the official Linux x86_64 archive and checksum into a new tools directory. Does not change existing packages. If the release lacks the render executable, stops with diagnostics; no automatic upgrade or build. Archives results even on failure after report directory creation.

Uses same fixed qpos for all conditions, zero physics steps, fixed Left Camera, original XML copy and default visible groups 0–2. Half intensity, roughness 0.1, metallic 0.8 are temporary independent capability probes, not calibrated values. Both backends use same inputs, repeated baseline estimates noise (threshold max(1e-5,10× repeat MAE)). Image changes alone do not establish photometric equivalence, camera pose correctness, texture fidelity, or sensor latency. Fixed base is the source candidate rather than Isaac runtime drift. PBR Python integration is not tested by this CLI audit.

Official documentation: https://mujoco.readthedocs.io/en/3.15.0/programming/samples.html#render
