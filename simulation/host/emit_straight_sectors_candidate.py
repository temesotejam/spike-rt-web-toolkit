"""Export a straight-sector candidate without changing main or flashing.
Production runtime calibration and course selection remain unchanged.
"""
import argparse,hashlib,json,shutil
from pathlib import Path
import test_straight_sectors as trial
HOST=Path(__file__).resolve().parent
SOURCE='PID_Line_Tracer_V2_G_Field.c'
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--app',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--config',required=True,choices=['postblue500_early',*trial.SELECTED_TRIALS])
    a=p.parse_args();app=a.app.resolve();out=a.output.resolve()
    if out.exists() or out.is_relative_to(app):p.error('Output must be a new directory outside input app')
    original=(app/SOURCE).read_text();candidate=trial.patch(original,a.config)
    shutil.copytree(app,out);(out/SOURCE).write_text(candidate)
    for name in ('route_distance_observer.h','route_temporal_observer.h','route_distance_observer_ensemble.h'):
        shutil.copy2(HOST/name,out/name)
    (out/'STRAIGHT_SECTOR_CANDIDATE.json').write_text(json.dumps({
        'config':a.config,'base_sha256':hashlib.sha256(original.encode()).hexdigest(),
        'candidate_sha256':hashlib.sha256(candidate.encode()).hexdigest(),
        'status':'simulation candidate; verify corresponding strict validation report, target compile and physical test',
        'note':'Runtime calibration/menu/port configuration and goal/crossing checks inherited. Not published or flashed.'
    },indent=2))
    print(out)
if __name__=='__main__':main()
