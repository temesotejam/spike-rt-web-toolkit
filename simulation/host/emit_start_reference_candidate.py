"""Export a provisional real-device app candidate without modifying main.
Keep the actual runtime white/black calibration behavior unchanged.
"""
import argparse,hashlib,json,shutil
from pathlib import Path
import test_start_robustness as trial
HOST=Path(__file__).resolve().parent
SOURCE='PID_Line_Tracer_V2_G_Field.c'
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--app',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True,
                   help='New directory for isolated candidate; must not exist')
    a=p.parse_args();app=a.app.resolve();out=a.output.resolve()
    if out.exists():p.error('Output exists; refusing to overwrite')
    if out.is_relative_to(app):p.error('Output must be outside the input app')
    src=(app/SOURCE).read_text()
    candidate=trial.launch_patch(src,'ref_temporal_safe')
    shutil.copytree(app,out)
    (out/SOURCE).write_text(candidate)
    for h in ('route_distance_observer.h','route_temporal_observer.h','route_distance_observer_ensemble.h'):
        shutil.copy2(HOST/h,out/h)
    (out/'START_REFERENCE_CANDIDATE.json').write_text(json.dumps({
      'config':'ref_temporal_safe','base_sha256':hashlib.sha256(src.encode()).hexdigest(),
      'candidate_sha256':hashlib.sha256(candidate.encode()).hexdigest(),
      'status':'host-simulation tested; requires target build and real-course validation',
      'placement':'R B black, D white; L B white, D black',
      'note':'Calibration and motor/port configuration inherited. Not auto-published or flashed.'
    },indent=2))
    print(out)
if __name__=='__main__':main()
