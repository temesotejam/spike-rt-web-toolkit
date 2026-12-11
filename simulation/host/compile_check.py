"""Compile the unmodified firmware against host-only API declarations."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HOST = Path(__file__).resolve().parent
APP = ROOT / "apps/assignments/PID_Line_Tracer_V2"

def main():
    with tempfile.TemporaryDirectory() as tmp:
        inc = Path(tmp)
        headers = ["kernel.h", "kernel_cfg.h", "t_syslog.h", "syssvc/serial.h",
                   "serial/serial.h"]
        headers += ["spike/pup/" + x + ".h" for x in ("motor", "colorsensor", "forcesensor")]
        headers += ["spike/hub/" + x + ".h" for x in
                    ("button", "battery", "display", "speaker", "light", "imu")]
        for name in headers:
            p = inc / name
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text('#include "host_spike.h"\n')
        subprocess.run(["cc", "-std=c11", "-Werror=implicit-function-declaration",
                        "-I", str(inc), "-I", str(HOST), "-I", str(APP),
                        "-c", str(APP / "PID_Line_Tracer_V2.c"),
                        "-o", str(inc / "firmware.o")], check=True)
        print("HOST FIRMWARE COMPILE OK (object only)")
        exe = inc / "host_smoke"
        subprocess.run(["cc", "-std=c11", "-I", str(HOST), str(HOST / "host_spike.c"),
                        str(inc / "firmware.o"), "-lm", "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True, timeout=10)
        run = subprocess.run([str(exe), 'run'], check=True, timeout=10, capture_output=True, text=True)
        print(run.stdout, run.stderr)
        assert 'run finished; return to menu' in run.stderr
        assert 'stopped by force sensor C' in run.stderr
        assert 'samples=10 overwritten=0' in run.stderr
        plant = subprocess.run([str(exe), 'run', 'plant'], check=True, timeout=10, capture_output=True, text=True)
        print(plant.stdout, plant.stderr)
        assert 'HOST PLANT x=' in plant.stdout
        assert 'stopped by force sensor C' in plant.stderr
        course = ROOT / "simulation/course_lines_color.png"
        if course.exists():
            out = ROOT / "simulation/output/competition"
            out.mkdir(parents=True, exist_ok=True)
            ppm = inc / "course.ppm"
            fixtures = inc / "fixtures"
            import sys
            subprocess.run([sys.executable,str(HOST/"prepare_course.py"),str(course),str(ppm)],check=True)
            subprocess.run([sys.executable,str(HOST/"extract_fixtures.py"),str(course),str(fixtures)],check=True)
            subprocess.run([sys.executable,str(HOST/"run_fixtures.py"),str(exe),str(course),str(ppm),str(fixtures/"fixtures.json"),str(out)],check=True)
            return
        print("COMPETITION NOT RUN: missing original course PNG")
        long = subprocess.run([str(exe), 'run', 'plant', 'long'], check=True, timeout=10, capture_output=True, text=True)
        traces = [line.removeprefix('TRACE,') for line in long.stdout.splitlines() if line.startswith('TRACE,')]
        out = ROOT / 'simulation/output'
        out.mkdir(parents=True, exist_ok=True)
        (out / 'firmware_trajectory.csv').write_text('time_us,x_mm,y_mm,heading_rad,left_dps,right_dps\n' + '\n'.join(traces) + '\n')
        print(long.stderr)
        print('HOST LONG TRACE', len(traces), traces[-1])
        import sys, json, math
        sys.path.insert(0, str(ROOT / 'simulation'))
        from baseline import nearest, P
        poses = [tuple(map(float, row.split(','))) for row in traces]
        distances = [nearest(p[1], p[2]) for p in poses]
        metrics = {
            'trace_samples': len(poses),
            'trace_duration_s': (poses[-1][0]-poses[0][0])/1e6,
            'max_cross_track_mm': max(d[0] for d in distances),
            'final_segment': distances[-1][1],
            'goal_distance_mm': math.hypot(poses[-1][1]-P[-1][0], poses[-1][2]-P[-1][1]),
            'goal_reached': any(d[1]==2 and math.hypot(p[1]-P[-1][0],p[2]-P[-1][1])<50 for p,d in zip(poses,distances)),
            'recovery_entries': long.stderr.count('BOUNDARY recovery LS='),
            'reacquisitions': long.stderr.count('BOUNDARY reacquired'),
            'line_lost_stop': 'BOUNDARY recovery limit' in long.stderr,
        }
        (out / 'firmware_metrics.json').write_text(json.dumps(metrics, indent=2)+'\n')
        print('HOST METRICS', json.dumps(metrics))
        assert 'run finished; return to menu' in long.stderr

if __name__ == "__main__":
    main()
