#!/usr/bin/env python3
"""Compare tracked physical frames with a MATCHED Step 4D simulation CSV.

No synthetic observations generated or missing measurements imputed.
Standard library only. Experiment x is measured sheet center, and model x_mm
is modeled sheet center. x offsets are aligned at first observation.
"""
import argparse
import csv
import math
from pathlib import Path


def csv_rows(path):
    with open(path, newline='', encoding='utf-8-sig') as f:
        return list(csv.DictReader(row for row in f if not row.lstrip().startswith('#')))


def number(record, key):
    val = record.get(key, '')
    if val is None or not str(val).strip():
        return None
    try:
        num = float(val)
    except ValueError as e:
        raise ValueError(f"Invalid numeric {key}={val!r}") from e
    if not math.isfinite(num):
        raise ValueError(f"Nonfinite {key}")
    return num


def sample_series(rows, time_col, value_col):
    series = []
    for row in rows:
        t = number(row, time_col)
        v = number(row, value_col)
        if t is not None and v is not None:
            series.append((t, v))
    series.sort()
    if any(series[i+1][0] <= series[i][0] for i in range(len(series)-1)):
        raise ValueError(f"Nonunique time values for {value_col}")
    return series


def interpolate(points, t):
    if not points or t < points[0][0] or t > points[-1][0]:
        return None
    import bisect
    ts = [p[0] for p in points]
    j = bisect.bisect_left(ts, t)
    if j < len(points) and ts[j] == t:
        return points[j][1]
    if j == 0 or j == len(points):
        return None
    t0, v0 = points[j-1]; t1, v1 = points[j]
    return v0 + (v1-v0)*(t-t0)/(t1-t0)


def compare(exp_rows, sim_rows, trial_id):
    filtered = [r for r in exp_rows if r.get('trial_id', '').strip() == trial_id]
    if not filtered:
        raise ValueError(f"No experimental rows for trial {trial_id!r}. Fill frame_measurements.csv with REAL measurements first.")
    datasets = []
    for expcol, simcol, metric, align in [
        ('x_mm','x_mm','travel_displacement_mm',True),
        ('end_to_end_mm','end_to_end_mm','end_to_end_mm',False),
    ]:
        ex = sample_series(filtered, 'time_s', expcol)
        sim = sample_series(sim_rows, 't_s', simcol)
        if not ex or not sim:
            continue
        # Require t=0 observation to anchor displacement; prevents a false offset.
        if align and (abs(ex[0][0])>1e-9 or abs(sim[0][0])>1e-9):
            raise ValueError('x displacement requires t=0 in both experiment and simulation CSV')
        e0 = ex[0][1] if align else 0.
        s0 = sim[0][1] if align else 0.
        vals = []
        for t, value in ex:
            pred = interpolate(sim,t)
            if pred is None:
                continue
            actual = value-e0
            predicted = pred-s0
            vals.append({'trial_id':trial_id,'metric':metric,'time_s':t,'measured_mm':actual,
                         'simulated_mm':predicted,'error_mm':predicted-actual})
        if vals:
            errs = [r['error_mm'] for r in vals]
            datasets.append((metric, {'n':len(errs),'mae_mm':sum(map(abs,errs))/len(errs),
                                      'rmse_mm':math.sqrt(sum(e*e for e in errs)/len(errs)),
                                      'max_abs_error_mm':max(map(abs,errs))}, vals))
    if not datasets:
        raise ValueError('No usable overlapping measured quantities. Record x_mm or end_to_end_mm at times within simulation range.')
    return datasets


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--experiment',required=True)
    p.add_argument('--simulation',required=True)
    p.add_argument('--trial-id',required=True)
    p.add_argument('--out', help='Write frame residuals to this CSV')
    args=p.parse_args(argv)
    groups=compare(csv_rows(args.experiment),csv_rows(args.simulation),args.trial_id)
    for metric,stats,_ in groups:
        print(f"{metric}: n={stats['n']}, MAE={stats['mae_mm']:.5f} mm, RMSE={stats['rmse_mm']:.5f} mm, max|error|={stats['max_abs_error_mm']:.5f} mm")
    if args.out:
        path=Path(args.out);path.parent.mkdir(parents=True,exist_ok=True)
        with path.open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=['trial_id','metric','time_s','measured_mm','simulated_mm','error_mm'])
            writer.writeheader()
            for _,_,rows in groups:writer.writerows(rows)
        print('Wrote',path)
    return 0

if __name__=='__main__':
    raise SystemExit(main())
