# ME696 v0.17 — candidate node12-to-node11 contact transfer

This version tests the signed-normal release identified around 360.5–361 degrees.

* **Requires** the existing corrected v0.8, v0.9, v0.11, v0.13, v0.15, and v0.16 model Python scripts.
* Does **not** overwrite older source files or results. Reference v0.16 is replayed internally; its CSV writer is temporarily disabled during replay.
* Brackets zero of the signed node-12 normal from the fixed-node-12 equilibrium using node 11 as a secondary normal-force contributor.
* Preserves node 11 world-space X and audits immediate geometry reset, post-solve jump, nonpenetration, and a **post-fitted** node-wise Coulomb cone.
* Continues a node-11 fixed-anchor branch only while its numerical screening tests pass.
* This is NOT coupled friction/contact mechanics or certified rolling. Signed force reconstruction and force cone are diagnostic. Near-neighbor finite-thickness collision and contact kinematics are not certified.

## Run on Mac

```bash
cd ~/Documents/ME696_Final_Project/02_Modeling
unzip -o ~/Downloads/ME696_v17_Node12_to11_Transfer.zip
python3 model/node12_to11_transfer_v17.py --end-deg 370 --step-deg 0.5 | tee results/v17_terminal_log.txt
```

Output: `results/v17_node12_to11_trial.csv`.

To restore the unmodified v0.16 file after the optional 361-degree diagnostic added earlier, use your backup (`model/node0_release_v16_before_361_diagnostic.py`) if desired; the new script works with either version.
