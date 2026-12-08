# ME696 v0.12 — Second Contact-Transfer Candidate

## Purpose

Check the candidate **node 7 → node 6** contact-release event after the earlier **node 8 → node 7** candidate transfer at 101.808594°.

This is a **quasi-static geometry and contact-reaction diagnostic**. It does **not** implement physical rolling dynamics, contact complementarity solved simultaneously with shape, calibrated friction, or slip.

## Requirements

Run in the existing `02_Modeling/` directory, with:

- `model/magnetic_strip.py`
- `model/free_contact_strip.py`
- `model/contact_equilibrium_v08.py` **with the redundant anchor inequality already removed**
- `model/contact_transfer_v09.py`
- `model/multicontact_friction_v11.py`
- NumPy and SciPy

The package only installs `model/second_contact_transfer_v12.py` and this README; it does not overwrite earlier versions.

## Run

```bash
cd ~/Documents/ME696_Final_Project/02_Modeling
unzip -o ~/Downloads/ME696_v12_Second_Contact_Transfer.zip
python3 model/second_contact_transfer_v12.py --end-deg 150 --scan-step-deg 0.5 | tee results/v12_terminal_log.txt
```

Output: `results/v12_second_transfer.csv`.

## Local benchmark (12 segments, mu=0.35, assumed density 1800 kg/m³)

- Signed node-7 reaction crosses through zero between 145.902344° and 145.906250°.
- Midpoint candidate event: **145.904297°**.
- Node 6 already has zero floor gap at event; its world x coordinate is preserved during the trial anchor change.
- Numerical instantaneous reset and same-angle re-equilibration displacement were below displayed precision.
- Post-switch force fit passed, and candidate branch continued through 150° with node 7 lifting to approximately 23.57 µm clearance.

All values depend on the discretized magnetic model and assumed parameters. Event bracketing uses the **signed reaction** of the incumbent node, with force-residual and successor-contact checks. Force fitting after the shape solve does **not** prove unique contact reactions or physically realizable locomotion. `cone_audit` allows independent tangential contact reactions; these are not coupled to the deformation solve.

## Important limitations

1. First transfer is **prescribed**, not recomputed automatically in this script.
2. The second successor node **6 is specifically tested**; the script does not search every possible node.
3. A small reaction residual and nonnegative cone forces show conditional static feasibility of the chosen geometry, not dynamic accessibility or no-slip kinematics through arbitrary states.
4. Node-only floor gaps and the polygonal centerline neglect finite-thickness edge contact and full self-contact.
5. `mu` and `density` are assumptions, not measurements; the physical roll distance remains unvalidated.
