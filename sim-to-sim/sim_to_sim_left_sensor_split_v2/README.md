# Left sensor split V2 (Isaac-only, 180 s)
Reuse the native A0509 manual-physics route: simulate/fetch_results/ExistingStageClock.advance, with automatic physics disabled during app updates. 60 Hz physics, one app update per six steps, left RGB 10 Hz, 1280×720. Disable secondary camera explicitly. No original file edits. The 24 marker positions and prior strict criteria remain unchanged; first image per marker code and early failures retained. Manual clock, real PhysX callbacks and raw rendering metadata are independently recorded. Rendering must produce zero extra physics steps. Camera metadata time may not track the manual clock; a discrepancy fails freshness rather than being replaced with a synthetic timestamp. Marker errors remain failures; visibility causes require further isolation. This is an Isaac-only short diagnostic, not a new 30-minute approval. Runtime not tested here. The historical asset hashes must match.

```bash
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
unzip ~/Downloads/sim_to_sim_left_sensor_split_v2.zip
bash sim_to_sim_left_sensor_split_v2/run.sh
```
Upload reports/alignment/left_sensor_split_v2_<timestamp>_<pid>.tar.gz. If native API/metadata behavior differs, the archive records the failure. The original A0509 source finally block restores automatic physics; the injection also restores the prior setting. No new dependencies or renderer rebuild.

V2 fixes source inspection of the dynamically executed class by reading its original AST, registers injected source in linecache for accurate traceback lines, and rejects internal fatal exceptions and callback count mismatches. No acceptance threshold changes.
