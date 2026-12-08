ME 696 v0.4 friction-limited rotation sweep

Place rolling_contact_v04.py inside the EXISTING
~/Documents/ME696_Final_Project/02_Modeling/model/ directory.
It imports magnetic_strip.py and free_contact_strip.py from that directory.

Run from 02_Modeling:
python3 model/rolling_contact_v04.py --segments 12 --steps 13 | tee results/v04_terminal_log.txt

This is a provisional quasi-static contact/friction experiment, not a verified
rolling dynamics simulation. It assumes an effective dry-friction coefficient
of 0.35 and density 1800 kg/m3, neither calibrated. It does not enforce
local no-slip rolling contacts. Review v04_LIMITATIONS.md before use in report.

Expected outputs in results/:
v04_rotation_sweep.csv, v04_rotation_sweep.png,
v04_rotation_shapes.png, v04_LIMITATIONS.md

It does not modify the prior v0.3 solver or other results.
