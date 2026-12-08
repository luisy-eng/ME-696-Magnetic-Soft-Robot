#!/usr/bin/env python3
"""Safe ME696 modeling-folder audit and optional reversible legacy-source cleanup.

Default: dry-run and write inventory/manifest. --apply moves only known legacy
scripts not referenced (including plain-text dynamic module references) by any
kept Python file. It never deletes files or touches results/validation.
"""
import argparse, ast, csv, datetime, hashlib, json, re, shutil
from pathlib import Path

KEEP_ENTRYPOINTS = {
 'full_cycle_reconstruction_v21.py', 'trajectory_geometry_export_v20.py',
 'analyze_geometry_v20.py', 'physical_consistency_audit_v22.py',
 'plot_consistency_v22.py', 'local_convergence_v23.py',
 'angular_convergence_v23.py', 'friction_locomotion_audit_v24.py',
 'auto_adjacent_transfer_v19.py', 'magnetic_strip.py',
}
# Only explicitly identifiable superseded *experiment entrypoints* are eligible.
LEGACY_CANDIDATES = {
 'rolling_contact_v06.py','contact_reactions_v07.py',
 'contact_transfer_continuity_audit.py','automatic_contact_transfer_v10.py',
 'second_contact_transfer_v12.py','contact_geometry_audit_v14.py',
 'node11_contact_diagnostic.py','node10_contact_diagnostic.py',
 'node0_release_v16_before_361_diagnostic.py',
}

def imported_local_names(path, modules):
    text = path.read_text(encoding='utf-8',errors='replace')
    found=set()
    try:
        tree=ast.parse(text)
        for n in ast.walk(tree):
            if isinstance(n,ast.Import):
                for alias in n.names:
                    name=alias.name.split('.')[0]
                    if name in modules:found.add(name)
            elif isinstance(n,ast.ImportFrom) and n.module:
                name=n.module.split('.')[0]
                if name in modules:found.add(name)
    except SyntaxError:
        pass
    # Detect string-based imports and references (conservative protection).
    for mod in modules:
        if re.search(r'(?<![\w])'+re.escape(mod)+r'(?![\w])',text):
            found.add(mod)
    return found

def sha256(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for part in iter(lambda:f.read(1024*1024),b''):h.update(part)
    return h.hexdigest()

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--root',type=Path,default=Path.cwd(),help='02_Modeling folder')
    ap.add_argument('--apply',action='store_true',help='Move eligible unused scripts to timestamped archive')
    ap.add_argument('--restore',type=Path,help='Restore archive using its manifest.json')
    args=ap.parse_args();root=args.root.expanduser().resolve()
    if not (root/'model').is_dir() or not (root/'results').is_dir():
        ap.error(f'Expected model/ and results/ in {root}; no changes made')
    if args.restore:
        archive=args.restore.expanduser().resolve()
        manifest=archive/'manifest.json'
        if not manifest.is_file():ap.error(f'Missing {manifest}')
        moved=json.loads(manifest.read_text())['moved']
        for item in moved:
            dest=root/item['relative_path'];src=archive/item['relative_path']
            if dest.exists():
                print('SKIP existing:',dest);continue
            if not src.is_file() or sha256(src)!=item['sha256']:
                print('SKIP missing or altered archive:',src);continue
            dest.parent.mkdir(parents=True,exist_ok=True);shutil.move(str(src),str(dest))
            print('RESTORED:',item['relative_path'])
        return
    model=root/'model'
    py={p.stem:p for p in model.glob('*.py') if p.is_file()}
    entry={name[:-3] for name in KEEP_ENTRYPOINTS if name[:-3] in py}
    # Protect every unknown file, even if it resembles a test.
    legacy={name[:-3] for name in LEGACY_CANDIDATES if name[:-3] in py}
    protected=set(py)-legacy
    protected|=entry
    deps={mod:imported_local_names(p,set(py)-{mod}) for mod,p in py.items()}
    changed=True
    while changed:
        before=len(protected)
        for mod in list(protected):protected.update(deps[mod])
        changed=(before!=len(protected))
    eligible=sorted(legacy-protected)
    now=datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    report=root/f'MODELING_CLEANUP_REPORT_{now}.txt'
    lines=[f'ME696 Modeling Cleanup Inventory: {root}',
           'Default is dry-run. Results and validation are NEVER moved by this script.',
           f'Python files: {len(py)} | Protected: {len(protected)} | Eligible legacy entrypoints: {len(eligible)}','',
           'PROTECTED SOURCE MODULES:',*[f'  model/{m}.py' for m in sorted(protected)],'',
           'ELIGIBLE TO ARCHIVE (not referenced from protected sources):',
           *([f'  model/{m}.py' for m in eligible] or ['  none']),'',
           'OTHER FOLDERS (inventory, no changes):']
    for sub in ('results','validation'):
        d=root/sub
        if d.is_dir():
            allfiles=[p for p in d.rglob('*') if p.is_file()]
            lines.append(f'  {sub}: {len(allfiles)} files, {sum(p.stat().st_size for p in allfiles)/1024**2:.2f} MiB')
        else:lines.append(f'  {sub}: missing')
    lines += ['','IMPORTANT: Retain v20_geometry_states.csv for v21 reconstruction;',
              'retain v21_full_cycle_geometry.csv and v21_full_cycle_summary.csv;',
              'retain v22, v23, v24 final audit files, modeling_baseline_v24, and validation/.',
              'This tool does not remove any results or model dependencies.']
    report.write_text('\n'.join(lines)+'\n')
    print('\n'.join(lines));print('\nREPORT:',report)
    if not args.apply:
        print('DRY RUN ONLY. No files moved. To archive eligible sources, rerun with --apply.')
        return
    if not eligible:
        print('Nothing eligible to archive.');return
    archive=root/'_Archive'/'superseded_model_scripts'/now
    archive.mkdir(parents=True,exist_ok=False)
    manifest={'root':str(root),'created':now,'moved':[]}
    for mod in eligible:
        src=py[mod];rel=src.relative_to(root);dest=archive/rel
        digest=sha256(src);dest.parent.mkdir(parents=True,exist_ok=True)
        shutil.move(str(src),str(dest))
        manifest['moved'].append({'relative_path':str(rel),'sha256':digest})
        print('ARCHIVED:',rel)
    (archive/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print('ARCHIVE:',archive)
    print(f'RESTORE: python3 modeling_cleanup.py --root "{root}" --restore "{archive}"')

if __name__=='__main__':main()
