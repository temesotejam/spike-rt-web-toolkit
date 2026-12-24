"""Collect deterministic v6 host runs into small auditable CSVs.
Requires the completed run_field_suite output directories. No real logs or
plant coordinates are exposed to the controller; truth is evaluation only.
"""
from pathlib import Path
import argparse, json, pandas as pd

def read_suite(folder):
    folder=Path(folder)
    a=pd.read_csv(folder/'results.csv')
    a.insert(0,'suite',folder.name)
    if 'sensor_phase' not in a:a['sensor_phase']=0
    for i,r in a.iterrows():
        root=folder/r.candidate/r.profile
        if r.sensor_phase:root=root/f'phase-{int(r.sensor_phase)}'
        name=f'{r.route}_{r.forward:g}_55_{r.disturbance}'
        if r.footprint!=14:name+=f'_spot{r.footprint:g}_spacing24'
        p=root/(name+'.json')
        if not p.exists():raise FileNotFoundError(p)
        j=json.loads(p.read_text())
        c=j['accepted_crossings'];angles=[v['heading_error_deg'] for v in c]
        a.loc[i,'cross_truth_ok']=bool(j['cross_truth_ok'])
        a.loc[i,'accepted_crossings']=len(c)
        a.loc[i,'max_heading_error_deg']=max(angles,default=float('nan'))
        a.loc[i,'accepted_within_1deg']=sum(v<=1 for v in angles)
        log=p.with_suffix('.log').read_text()
        fails=[s.split('BRANCH_V6',1)[1].strip() for s in log.splitlines() if 'BRANCH_V6' in s]
        fails += [s.split('FIELD_BRANCH',1)[1].strip() for s in log.splitlines() if 'FIELD_BRANCH' in s and 'curvature confirmed' not in s]
        a.loc[i,'branch_diagnostic']='; '.join(fails)
    return a

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--root',type=Path,default=Path('/tmp'))
    ap.add_argument('--output',type=Path,default=Path('.'))
    o=ap.parse_args();o.output.mkdir(exist_ok=True,parents=True)
    groups={
      'branch_first':['branchv6-first','branchv6-exit','branchv6-holdout','branchv6-mirror'],
      'branch_L':['branchv6-both','branchv6-entryL','branchv6-preaim'],
      'grid':['gridv6-first','v6-integrated','v6-grid-refine','v6-final-fused'],
      'final':['v6-final-normal','v6-final-R','v6-final-L','v6-final-holdout','v6-adapt-R','v6-final-reg-R','v6-final-reg-L','v6-final-holdout-L','v6-selected-normal'],
    }
    for key,names in groups.items():
        a=pd.concat([read_suite(o.root/name) for name in names],ignore_index=True)
        a=a.sort_values(['suite','candidate','profile','route','disturbance','forward','footprint','sensor_phase'])
        a.to_csv(o.output/f'v6_{key}_cases.csv',index=False,float_format='%.6f')
    # Compact exact selected candidate cases. R-only adaptive condition does
    # not affect L, so the L mirror trial with 'final' is logically identical.
    selected=pd.concat([read_suite(o.root/name) for name in ('v6-selected-normal','v6-final-reg-R','v6-final-reg-L','v6-adapt-R','v6-final-holdout-L')],ignore_index=True)
    selected.to_csv(o.output/'v6_selected_cases.csv',index=False,float_format='%.6f')
    print(selected.groupby(['suite','route']).agg(n=('front_ok','size'),front=('front_ok','sum'),full=('success','sum')).to_string())
    ok=selected[selected.success]
    print('selected overall:',len(selected),int(selected.front_ok.sum()),int(selected.success.sum()),
          'successful accepted within 1deg',int(ok.accepted_within_1deg.sum()),'/',int(ok.accepted_crossings.sum()),
          'max heading error',ok.max_heading_error_deg.max())
if __name__=='__main__':main()
