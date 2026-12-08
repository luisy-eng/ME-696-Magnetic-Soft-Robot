ME 696 - Modeling folder cleanup (safe, reversible)

Place modeling_cleanup.py in the 02_Modeling directory.

1. DRY RUN / INVENTORY (no changes):
   python3 modeling_cleanup.py

2. Read the report, especially protected modules and archive candidates.
   This script deliberately leaves all results and validation untouched.

3. If the proposed source-file changes are acceptable:
   python3 modeling_cleanup.py --apply

4. To restore moved files, use the exact --restore command printed on completion.

The script leaves unknown sources untouched and computes a conservative local
module dependency closure. It only moves a short explicit allowlist of older
standalone diagnostic scripts if none of the protected code references them.
It never deletes a file. It cannot verify the actual Mac folder until run there.
