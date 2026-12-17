"""Export an isolated real-device candidate; no main publish or flash.
The source patch uses production calibration and no host truth.
"""
import argparse,hashlib,json,shutil
from pathlib import Path
import test_global_speed as trial
HOST=Path(__file__).resolve().parent
SOURCE='PID_Line_Tracer_V2_G_Field.c'
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--app',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--config',required=True,choices=['global_lr_balanced','global_lr_safe','global_lr_ref_only','global_lr_guarded'])
    a=p.parse_args()
    app=a.app.resolve();out=a.output.resolve()
    if out.exists() or out.is_relative_to(app):p.error('Output must be a new directory outside the input app')
    original=(app/SOURCE).read_text()
    candidate=trial.patch(original,a.config)
    shutil.copytree(app,out)
    (out/SOURCE).write_text(candidate)
    for name in ('route_distance_observer.h','route_temporal_observer.h','route_distance_observer_ensemble.h'):
        shutil.copy2(HOST/name,out/name)
    (out/'GLOBAL_SPEED_CANDIDATE.json').write_text(json.dumps({
        'config':a.config,
        'base_sha256':hashlib.sha256(original.encode()).hexdigest(),
        'candidate_sha256':hashlib.sha256(candidate.encode()).hexdigest(),
        'status':'experimental; check validation report for selected config; target compile and hardware test required',
        'placement':'R B black, D white; L B white, D black',
        'note':'Motor, sensor, runtime calibration, menu and stopping behavior inherited. Not published or flashed.'
    },indent=2))
    print(out)
if __name__=='__main__':main()
