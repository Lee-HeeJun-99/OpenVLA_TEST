# Left HDR AOV V2
Run from sim-to-sim: bash sim_to_sim_left_hdr_aov_v2/run.sh [previous archive]
Uses exact prior left_hdr_aov archive SHA256, no Isaac rerun. LdrColor is a diagnostic reference only, guarded against archived production RGB at unchanged MAE <=0.02; original RGB annotator mismatch is retained. Nine exact MuJoCo RGB replay checks before each float capture. Existing patch inputs checked against previous hashes; source/binary temporarily rebuilt then restored and checked. No concurrent builds/renders; SIGKILL or power loss may prevent restoration. No model tuning, depth/right reads, physics integration or production approval. GPU execution untested locally. HDR equivalence remains unproven.
Output: reports/alignment/left_hdr_aov_v2_<timestamp>_<pid>.tar.gz
