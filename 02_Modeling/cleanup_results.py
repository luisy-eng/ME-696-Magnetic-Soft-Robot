from pathlib import Path
import argparse
import json
import re
import shutil

root = Path(__file__).resolve().parent
results = root / "results"
archive = root / "_Archive" / "results_legacy"

parser = argparse.ArgumentParser()
parser.add_argument("--apply", action="store_true")
args = parser.parse_args()

# Only historical v03-v18 top-level result entries.
pattern = re.compile(r"^v(0[3-9]|1[0-8])(?:_|$)")

candidates = sorted(
    p for p in results.iterdir()
    if pattern.match(p.name)
)

print("=== ME696 RESULTS CLEANUP ===")
print("Mode:", "APPLY" if args.apply else "DRY RUN")
print("Historical entries:", len(candidates))

for p in candidates:
    print("ARCHIVE:", p.name)

print("\nProtected:")
print("  v19 and later results")
print("  modeling_baseline_v24/")
print("  FINAL_REPRODUCIBILITY_LOG.txt")
print("  validation/")
print("  all model source files")

if not args.apply:
    print("\nNo files moved.")
    print("Rerun with --apply after reviewing.")
    raise SystemExit(0)

archive.mkdir(parents=True, exist_ok=True)
moved = []

for p in candidates:
    destination = archive / p.name

    if destination.exists():
        print("SKIPPED (already exists):", p.name)
        continue

    shutil.move(str(p), str(destination))
    moved.append({
        "original": str(p.relative_to(root)),
        "archive": str(destination.relative_to(root))
    })

manifest = archive / "cleanup_manifest.json"

if manifest.exists():
    previous = json.loads(manifest.read_text())
else:
    previous = []

manifest.write_text(
    json.dumps(previous + moved, indent=2)
)

print(f"\nArchived {len(moved)} entries.")
print("Manifest:", manifest)
