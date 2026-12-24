"""Reproduce the fixed fidelity-v4 audit matrix without changing firmware."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import shlex
import subprocess
import sys

HERE = Path(__file__).resolve().parent

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--jobs', type=int, default=2)
    parser.add_argument('--app', type=Path)
    parser.add_argument('--post', type=Path)
    parser.add_argument('--prefix',default='',help='optional suite-name prefix')
    parser.add_argument('--remove-optical-surfaces',action='store_true')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    suites = [shlex.split(line) for line in (HERE/'fidelity_v4_matrix.txt').read_text().splitlines() if line.strip() and line.startswith(args.prefix)]
    def run(fields):
        name, *opts = fields
        command = [sys.executable, str(HERE/'run.py'), '--output', str(args.output/name), *opts]
        if args.app:
            command += ['--app', str(args.app.resolve())]
        if args.post:
            command += ['--post', str(args.post.resolve())]
        with (args.output/(name+'.log')).open('w') as log:
            # The model is intentionally tested even in failing cases. Do not
            # use --require-all: failure is evidence, not a runner crash.
            subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=True)
        if args.remove_optical_surfaces:(args.output/name/'optical_surface.ppm').unlink(missing_ok=True)
        print(name, flush=True)
    with ThreadPoolExecutor(max_workers=max(1,args.jobs)) as pool:
        list(pool.map(run,suites))

if __name__=='__main__':
    main()
