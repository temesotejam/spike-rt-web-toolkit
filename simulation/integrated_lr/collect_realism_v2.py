"""Collect auditable compact case tables from suite output directories."""
import argparse
import csv
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    groups = {name: [] for name in ('legacy', 'enhanced', 'overhang5', 'sensitivity')}
    for line in (HERE/'realism_v2_matrix.txt').read_text().splitlines():
        if not line.strip():
            continue
        suite = line.split()[0]
        src = args.input/suite/'summary.json'
        cases = json.loads(src.read_text())['cases']
        group = next((g for g in ('legacy','enhanced','overhang5') if suite.startswith(g+'-')), 'sensitivity')
        for r in cases:
            result = r['result'] or {}
            cup = r['cups'].get('grid', {})
            rows = groups[group]
            rows.append(dict(suite=suite, case=r['case_key'], front_ok=int(r['first_ok']),
                navigation_ok=int(r['navigation_success']), contact_audit_ok=int(r['success']),
                reason=result.get('reason', 'no_handoff'), events='/'.join(map(str, r['events'])),
                grid_x=result.get('nx'), grid_y=result.get('ny'), retries=result.get('retries'),
                finish_s=result.get('time'), goal_margin_mm=r['goal_margin_mm'],
                grid_displacement_mm=cup.get('displacement_mm'), grid_clear=int(r['grid_cup_clear']),
                red_touch=int(r['red_touch_ok']), red_touch_by_detection=r.get('red_touch_by_detection'),
                red_contact_offset_ms=r.get('red_contact_offset_ms'),
                both_lenses_outside_s=(r.get('optical_coverage') or {}).get('longest_both_outside_main_footprint_s'),
                maximum_accepted_yaw_error_deg=max((a['heading_error_deg'] for a in r['accepted_crossings']),default=None)))
    args.output.mkdir(parents=True, exist_ok=True)
    for name, rows in groups.items():
        if not rows:
            continue
        with (args.output/f'validation_realism_v2_{name}.csv').open('w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator='\n')
            writer.writeheader()
            writer.writerows(rows)
        print(name, len(rows), sum(r['front_ok'] for r in rows),
              sum(r['navigation_ok'] for r in rows), sum(r['contact_audit_ok'] for r in rows),
              sum(r['red_touch_by_detection'] is False for r in rows))

if __name__ == '__main__':
    main()
