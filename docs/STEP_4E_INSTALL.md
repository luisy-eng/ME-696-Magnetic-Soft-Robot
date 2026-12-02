# ME696 Step 4E — Literature provenance alignment patch

**Purpose:** Correct the Step 4D/2F simulator's parameter documentation without changing its physics. Hu et al. 2018 **Fig. 1a** explicitly lists 3.7 mm × 1.5 mm × 185 µm. Professor's Topic 1 instructions direct use of that paper for the provided robot. These are **literature reference values**, not measurements of the supplied class specimen.

### Installation (after Step 4D already installed)

```bash
cd ~/Documents/Masters/ME-696-Magnetic-Soft-Robot
# Stop the running server using Ctrl+C before unzipping.
unzip -o ~/Downloads/ME696_Step4E_Literature_Alignment_Patch.zip -d .
python3 -m web3d.server
```

Visit http://127.0.0.1:8765 and refresh with Cmd+Shift+R. Open **Controls → Advanced**. The literature geometry note and phase caveat should appear. The numerical inputs and outputs remain unchanged. The server's `/api/simulate` result now includes a `parameter_provenance` object. Step 2F/4B/4C/4D remain available.

**Do not overwrite recorded experimental data.** This archive does *not* replace `calibration/step4e/data/hardware_parameters.csv`, trial logs, or your own results. The extra file `literature_reference.csv` is a separate reference table.

See `docs/STEP_4E_LITERATURE_BASELINE.md` for experimental priorities and original-source distinctions.

### Tests

```bash
python3 -m pytest -q tests/test_literature_provenance.py
```

The project needs NumPy, and the preexisting solver modules must be present as when Step 4D was installed.
