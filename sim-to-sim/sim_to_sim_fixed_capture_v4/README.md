# Fixed Capture V4
Run `bash sim_to_sim_fixed_capture_v4/run.sh` from the existing sim-to-sim workspace.
Uses the previous V3 package unchanged except for a separate PhysX tensor kinematic refresh before USD synchronization. No integration step, no model or controller changes. Logs `kinematic_sync.json` before and after refresh; retains archived-pose and marker checks. API availability, articulation path, and behavior require testing in the installed Isaac Sim version. A failure stops comparison and archives logs. Result: reports/alignment/fixed_capture_v4_<timestamp>_<pid>.tar.gz.
