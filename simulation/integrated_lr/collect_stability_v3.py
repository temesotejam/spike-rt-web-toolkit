"""Collect reproducible per-case audit records from selected stability-v3 runs."""
import argparse,csv,json
from pathlib import Path
HERE=Path(__file__).resolve().parent

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args()
    groups={name:[] for name in ('enhanced','sensitivity','legacy')}
    for line in (HERE/'stability_v3_matrix.txt').read_text().splitlines():
        if not line.strip():continue
        suite=line.split()[0]
        data=json.loads((args.input/suite/'summary.json').read_text())
        assert data['candidate_front']=='front-u' and data['candidate_post']=='post-n'
        group='sensitivity' if suite.startswith('stable-extra-') else 'legacy' if suite.startswith('stable-legacy-') else 'enhanced'
        for r in data['cases']:
            res=r['result'] or {}
            grid=r['cups'].get('grid',{})
            oc=r.get('optical_coverage') or {}
            groups[group].append(dict(suite=suite,case=r['case_key'],front_ok=int(r['first_ok']),
                navigation_ok=int(r['navigation_success']),contact_audit_ok=int(r['success']),
                reason=res.get('reason','no_handoff'),events='/'.join(map(str,r['events'])),
                grid_x=res.get('nx'),grid_y=res.get('ny'),retries=res.get('retries'),
                finish_s=res.get('time'),goal_margin_mm=r['goal_margin_mm'],
                grid_clear=int(r['grid_cup_clear']),red_touch=int(r['red_touch_ok']),
                red_touch_by_detection=r.get('red_touch_by_detection'),
                red_contact_offset_ms=r.get('red_contact_offset_ms'),
                grid_displacement_mm=grid.get('displacement_mm'),outside=int(r['post_outline_outside'] is not None),
                both_lenses_outside_s=oc.get('longest_both_outside_main_footprint_s'),
                max_accepted_yaw_error_deg=max((v['heading_error_deg'] for v in r['accepted_crossings']),default=None)))
    args.output.mkdir(parents=True,exist_ok=True)
    for name,rows in groups.items():
        with (args.output/f'validation_stability_v3_{name}.csv').open('w',newline='') as f:
            wr=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
            wr.writeheader();wr.writerows(rows)
        print(name,len(rows),sum(r['front_ok'] for r in rows),sum(r['navigation_ok'] for r in rows),sum(r['contact_audit_ok'] for r in rows))

if __name__=='__main__':main()
