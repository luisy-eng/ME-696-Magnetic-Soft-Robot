ME696 v0.5 - Contact-point kinematics diagnostic (NOT a rolling predictor)

Install into ~/Documents/ME696_Final_Project/02_Modeling/model/:
  unzip -o ~/Downloads/ME696_v05_Contact_Diagnostic.zip -d model/

Run from 02_Modeling/:
  python3 model/rolling_contact_v05.py --segments 12 --steps 37 | tee results/v05_terminal_log.txt

Outputs in results/:
  v05_contact_sweep.csv
  v05_contact_sweep.png
  v05_contact_shapes.png
  v05_LIMITATIONS.md

NOTE: When no material node remains in contact across successive steps,
contact change is marked unresolved and x is frozen. The algorithm does not
claim to calculate physical rolling travel or distinguish slipping forces.

Only new files added. Nothing in existing modeling scripts is overwritten.
