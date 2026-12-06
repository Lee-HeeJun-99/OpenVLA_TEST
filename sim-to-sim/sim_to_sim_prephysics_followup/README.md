# Pre-Physics Follow-up
Run from ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim:

    unzip ~/Downloads/sim_to_sim_prephysics_followup.zip
    bash sim_to_sim_prephysics_followup/run.sh

Optional first argument: path to the exact original prephysics_20261206_125819_121626.tar.gz. SHA256 is pinned. The later repair archive is also checked if present. No model, source USD, controller, material or light tuning. Source and build binary/library are restored on ordinary exit or handled INT/TERM; abrupt power loss/SIGKILL is not covered. Do not run other jobs sharing this build simultaneously.

Stages: archived 14 HDR pairs (8 stable), source BRDF inventory, 20 fixed preflight marker positions and 100 moving marker frames, instrumented live Hold/Moving/Hold repeat (600 frames and 3600 actual mj_step per case). Six simulated ticks per 100ms slot; not independently paced 60Hz wall-clock ticks. Preserve all late frames and failed visibility cases. Frame-stage timing and GPU/CPU telemetry. Compare output against historical RGB hashes; compare independent hold repeat. Marker settings are diagnostic only, not production geometry. New grid fixed before running, no dropping failed markers.

Output: reports/alignment/prephysics_followup_*.tar.gz and .sha256. Summary explicitly leaves physics/production unapproved, even on exit 0. No right-camera HDR capture, new BRDF render, GPU-exposure timestamp, actual clipping test, actual VLA processor test or Cooked Hull inspection. Prior G06 unstable poses remain unresolved. No recurrence of a stall does not establish its cause or fix. GPU compile/run must be tested on host.
