"""Compile the unmodified firmware against host-only API declarations."""
from pathlib import Path
import os
import json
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
        anchor_test = inc / "test_route_t2_color_anchor"
        subprocess.run(["cc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-pedantic",
                        "-DROUTE_T2_COLOR_ANCHOR=1", str(HOST / "test_route_t2_color_anchor.c"),
                        "-o", str(anchor_test)], check=True)
        subprocess.run([str(anchor_test)], check=True, timeout=10)
        gap_test = inc / "test_route_edge_crossing_gap"
        subprocess.run(["cc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-pedantic",
                        "-DROUTE_CROSS_GAP_US=100000U", str(HOST / "test_route_edge_crossing.c"),
                        "-lm", "-o", str(gap_test)], check=True)
        subprocess.run([str(gap_test)], check=True, timeout=10)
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
            ppm = inc / "course.ppm"
            fixtures = inc / "fixtures"
            import sys
            subprocess.run([sys.executable,str(HOST/"prepare_course.py"),str(course),str(ppm)],check=True)
            subprocess.run([sys.executable,str(HOST/"extract_fixtures.py"),str(course),str(fixtures)],check=True)

            # Compile a diagnostic variant with only the normal PID error polarity reversed.
            # Recovery logic, motor model, sensor geometry and PID gains are otherwise identical.
            reverse_obj = inc / 'firmware_reverse_polarity.o'
            subprocess.run([
                'cc', '-std=c11', '-Werror=implicit-function-declaration',
                '-DLINE_STEERING_POLARITY=-1.0f',
                '-I', str(inc), '-I', str(HOST), '-I', str(APP),
                '-c', str(APP / 'PID_Line_Tracer_V2.c'), '-o', str(reverse_obj),
            ], check=True)
            reverse_exe = inc / 'host_reverse_polarity'
            subprocess.run([
                'cc', '-std=c11', '-I', str(HOST), str(HOST / 'host_spike.c'),
                str(reverse_obj), '-lm', '-o', str(reverse_exe),
            ], check=True)

            # Controlled host-only comparisons: baseline, spacing, then footprint.
            # Firmware source and PID gains remain unchanged.
            geometry_results = {}
            scenarios = ((24, 3), (20, 3), (24, 5), (24, 1))
            for spacing_mm, footprint_px in scenarios:
                key = str(spacing_mm) + 'mm_' + str(footprint_px) + 'px'
                out = ROOT / ('simulation/output/competition_' + key)
                scenario_env = os.environ.copy()
                scenario_env['HOST_SENSOR_CENTER_SPACING_MM'] = str(spacing_mm)
                scenario_env['HOST_SENSOR_FOOTPRINT_PX'] = str(footprint_px)
                subprocess.run(
                    [sys.executable, str(HOST/'run_fixtures.py'), str(exe),
                     str(course), str(ppm), str(fixtures/'fixtures.json'), str(out)],
                    check=True, env=scenario_env)
                metrics = json.loads((out / 'competition_metrics.json').read_text())
                geometry_results[key] = {
                    'sensor_spacing_mm': spacing_mm,
                    'sensor_footprint_px': footprint_px,
                    'checkpoint_passes': sum(1 for item in metrics.values() if item['checkpoint']),
                    'line_lost': sum(1 for item in metrics.values() if item['line_lost']),
                    'scenario_count': len(metrics),
                    'details': metrics,
                }
            comparison = ROOT / 'simulation/output/sensor_geometry_competition_comparison.json'
            reverse_key = 'steering_polarity_-1_24mm_3px'
            reverse_out = ROOT / ('simulation/output/competition_' + reverse_key)
            reverse_env = os.environ.copy()
            reverse_env['HOST_SENSOR_CENTER_SPACING_MM'] = '24'
            reverse_env['HOST_SENSOR_FOOTPRINT_PX'] = '3'
            subprocess.run(
                [sys.executable, str(HOST/'run_fixtures.py'), str(reverse_exe),
                 str(course), str(ppm), str(fixtures/'fixtures.json'), str(reverse_out)],
                check=True, env=reverse_env)
            reverse_metrics = json.loads((reverse_out / 'competition_metrics.json').read_text())
            geometry_results[reverse_key] = {
                'sensor_spacing_mm': 24,
                'sensor_footprint_px': 3,
                'steering_polarity': -1,
                'checkpoint_passes': sum(1 for item in reverse_metrics.values() if item['checkpoint']),
                'line_lost': sum(1 for item in reverse_metrics.values() if item['line_lost']),
                'scenario_count': len(reverse_metrics),
                'details': reverse_metrics,
            }

            comparison.write_text(json.dumps(geometry_results, indent=2) + chr(10))
            print('SENSOR GEOMETRY COMPETITION A/B', json.dumps(
                {key: {name: value for name, value in result.items() if name != 'details'}
                 for key, result in geometry_results.items()}, indent=2))

            # Full ordered 1->9 route using the same compiled firmware and host plant.
            ordered_runner = HOST / 'run_ordered_competition.py'
            ordered_route = ROOT / 'simulation/competition_route_waypoints.json'
            ordered_route_dir = ROOT / 'simulation/output/ordered_route'
            baseline_output = ROOT / 'simulation/output/ordered_route_firmware'
            subprocess.run([
                sys.executable, str(ordered_runner), str(exe),
                str(ppm), str(course), str(ordered_route),
                str(ordered_route_dir), str(baseline_output),
            ], check=True, timeout=420)

            # First opt-in closed-loop trial; durations are provisional, not tuned.
            route_obj = inc / 'firmware_route_sequence.o'
            subprocess.run(['cc', '-std=c11', '-Werror=implicit-function-declaration',
                '-DROUTE_SEQUENCE_EXPERIMENT=1', '-DROUTE_T2_US=4000000U',
                '-DROUTE_T6_US=1000000U', '-DROUTE_T7_US=3000000U',
                '-I', str(inc), '-I', str(HOST), '-I', str(APP),
                '-c', str(APP / 'PID_Line_Tracer_V2.c'), '-o', str(route_obj)], check=True)
            route_exe = inc / 'host_route_sequence'
            subprocess.run(['cc', '-std=c11', '-I', str(HOST),
                str(HOST / 'host_spike.c'), str(route_obj), '-lm', '-o', str(route_exe)], check=True)
            route_out = ROOT / 'simulation/output/ordered_route_sequence_trial'
            subprocess.run([sys.executable, str(ordered_runner), str(route_exe),
                str(ppm), str(course), str(ordered_route), str(ordered_route_dir),
                str(route_out)], check=True, timeout=420)
            print('ROUTE SEQUENCE TRIAL', (route_out / 'ordered_route_firmware_summary.json').read_text())
            route_log = (route_out / 'right_route_firmware.log').read_text().splitlines()
            print('ROUTE EVENT DIAGNOSTICS')
            for idx, line in enumerate(route_log):
                if 'ROUTE event=' in line or 'ROUTE crossing failed' in line:
                    print('\n'.join(route_log[max(0,idx-5):idx+6]))


            # Stage-wise joint optimization. Never tune unreachable events
            # against a failed prefix. Preserve all traces and event logs.
            trials = []
            def route_trial(angle, t2, t6, t7, angle8, speed=(185,100,95,225), merge34=0, settle_us=200000, partial=0, bias=15, pulse_us=350000, anchor=0, case=None, perturbation=None, gap_us=0, options=None, variant=None):
                key = f'{angle}_{t2}_{t6}_{t7}_{angle8}_m{merge34}_s{settle_us}_p{partial}_b{bias}_u{pulse_us}_' + '_'.join(map(str,speed))
                if case is not None:
                    key += f'_anchor{anchor}_gap{gap_us}_{case}'
                    if variant is not None:
                        key += f'_{variant}'
                obj = inc / f'route_opt_{key}.o'
                trial = inc / f'route_opt_{key}'
                subprocess.run(['cc', '-std=c11', '-Werror=implicit-function-declaration',
                    '-DROUTE_SEQUENCE_EXPERIMENT=1', f'-DROUTE_T2_COLOR_ANCHOR={anchor}', f'-DROUTE_CROSS_GAP_US={gap_us}U', f'-DROUTE_MERGE_34={merge34}', f'-DROUTE_SETTLE_US={settle_us}U',
                    f'-DROUTE_PARTIAL_34={partial}', f'-DROUTE_PARTIAL_BIAS_DPS={bias}.0f', f'-DROUTE_PARTIAL_MAX_US={pulse_us}U',
                    *[f'-D{k}={v}' for k,v in zip(('BASE_SPEED_STRAIGHT','BASE_SPEED_TURN','LINE_TRANSITION_MAX_SPEED','MAX_WHEEL_SPEED'),speed)],
                    f'-DROUTE_T2_US={int(t2*1000000)}U',
                    f'-DROUTE_T6_US={int(t6*1000000)}U', f'-DROUTE_T7_US={int(t7*1000000)}U',
                    f'-DROUTE_CORNER_1_TRIGGER_DEG={angle}.0f',
                    f'-DROUTE_CORNER_8_TRIGGER_DEG={angle8}.0f',
                    *[f'-D{k}={v}' for k, v in (options or {}).items()],
                    '-I', str(inc), '-I', str(HOST), '-I', str(APP),
                    '-c', str(APP / 'PID_Line_Tracer_V2.c'), '-o', str(obj)], check=True)
                subprocess.run(['cc', '-std=c11', '-I', str(HOST),
                    str(HOST / 'host_spike.c'), str(obj), '-lm', '-o', str(trial)], check=True)
                out = ROOT / f'simulation/output/route_opt_{key}'
                env = os.environ.copy()
                if case is not None:
                    env.update(HOST_TEST_ROUTE='right_route', HOST_START_LATERAL_MM='0',
                               HOST_START_HEADING_DEG='0', HOST_SENSOR_CENTER_SPACING_MM='24',
                               HOST_SENSOR_FOOTPRINT_PX='3')
                    env.update(perturbation or {})
                subprocess.run([sys.executable, str(ordered_runner), str(trial),
                    str(ppm), str(course), str(ordered_route), str(ordered_route_dir),
                    str(out)], check=True, timeout=420, env=env)
                m = json.loads((out / 'ordered_route_firmware_summary.json').read_text())['right_route']
                events = [line for line in (out / 'right_route_firmware.log').read_text().splitlines() if 'ROUTE ' in line]
                import re
                numbers = [int(x.group(1)) for line in events if (x := re.search(r'ROUTE event=(\d+)', line))]
                prefix = 0
                for n in numbers:
                    if n == prefix + 1: prefix = n
                failed = any('crossing failed' in line for line in events)
                valid = m['competition_route_pass'] and prefix == 8 and not failed
                row = dict(params=[angle,t2,t6,t7,angle8], speed=speed, merge34=merge34, settle_us=settle_us, partial=partial, bias=bias, pulse_us=pulse_us, events=events, prefix=prefix,
                    failed=failed, valid=valid, metrics=m)
                if case is None:
                    trials.append(row)
                    print('ROUTE OPT', json.dumps(row))
                else:
                    # Exact event order and a maximum-distance gate,
                    # not merely a rounded zero fraction of off-line samples.
                    row.update(anchor=anchor, gap_us=gap_us, case=case, perturbation=perturbation or {},
                               options=options or {}, variant=variant,
                               strict_pass=bool(valid and numbers == list(range(1, 9))
                               and m['host_exit_code'] == 0
                               and m['max_distance_to_course_line_px'] is not None
                               and m['max_distance_to_course_line_px'] <= 6.0))
                    print('ROUTE ROBUSTNESS', json.dumps({
                        'anchor': anchor, 'gap_us': gap_us, 'case': case, 'params': row['params'], 'variant': variant,
                        'bias': bias, 'pulse_us': pulse_us, 'pass': row['strict_pass'],
                        'events': numbers, 'markers': len(m['ordered_marker_visits']),
                        'lap': m['small_loop_revolutions'],
                        'max_line_distance_px': m['max_distance_to_course_line_px'],
                        'duration_s': m['duration_s']}))
                return row
            def rank(r):
                m = r['metrics']
                return (r['valid'], len(m['ordered_marker_visits']), r['prefix'],
                    not r['failed'], m['max_route_progress_fraction'],
                    -m['fraction_chassis_over_6px_from_line'],
                    -abs(m['small_loop_revolutions']-1), -m['duration_s'])
            for angle in (78,80,82,84,86):
                for t2 in (1,2,3,4,5):
                    route_trial(angle,t2,1,3,90)
            eligible = sorted((r for r in trials if r['prefix'] >= 5), key=rank, reverse=True)[:3]
            for r in eligible:
                angle,t2,_,_,_ = r['params']
                for t6 in (0.5,1.5,2.5,4):
                    for t7 in (1,2,4,6):
                        route_trial(angle,t2,t6,t7,90)
            eligible = sorted((r for r in trials if r['prefix'] >= 7), key=rank, reverse=True)[:3]
            for r in eligible:
                angle,t2,t6,t7,_ = r['params']
                for angle8 in (70,75,80,85):
                    route_trial(angle,t2,t6,t7,angle8)
            seeds = sorted(trials, key=rank, reverse=True)[:2]
            for r in seeds:
                angle,t2,t6,t7,angle8 = r['params']
                for speed in ((220,100,95,270),(260,120,105,320),
                              (300,140,115,360),(340,160,125,400),
                              (220,85,75,270),(160,85,75,225)):
                    ratio = 100 / speed[1]
                    for scale in (0.85,1.0,1.15):
                        route_trial(angle,round(t2*ratio*scale,2),
                            round(t6*ratio*scale,2),round(t7*ratio*scale,2),angle8,speed)
            # Controlled A/B/C comparison at identical speed and timing.
            for angle,t2,speed in ((86,3,(220,85,75,270)),(80,2,(185,100,95,225)),(90,4,(185,100,95,225))):
                for merge,settle in ((0,0),(0,200000),(1,0),(1,200000)):
                    route_trial(angle,t2,1,3,90,speed,merge,settle)
            # Partial steering comparison on the same baseline as the
            # complete and omitted crossing variants. Preserve every trace.
            for bias in (5,10,15,20,25,30):
                for pulse in (100000,200000,350000,500000):
                    route_trial(90,4,1,3,90,(185,100,95,225),0,200000,1,bias,pulse)
            # Refine the promising partial-steering region, then tune the
            # exit timers only on candidates that actually traverse the loop.
            refined = []
            for bias in (22,24,25,26,28):
                for pulse in (250000,300000,350000,400000,450000):
                    refined.append(route_trial(90,4,1,3,90,(185,100,95,225),0,200000,1,bias,pulse))
            loop_candidates = sorted((r for r in refined if
                len(r['metrics']['ordered_marker_visits']) >= 6 and
                0.85 <= r['metrics']['small_loop_revolutions'] <= 1.2),
                key=rank, reverse=True)[:2]
            for r in loop_candidates:
                for t6 in (0.5,1,1.5,2,3):
                    for t7 in (1,2,3,4,5):
                        route_trial(90,4,t6,t7,90,(185,100,95,225),0,200000,1,r['bias'],r['pulse_us'])
            finalists = sorted((r for r in trials if r.get('partial') and r['prefix'] >= 7
                and len(r['metrics']['ordered_marker_visits']) >= 7), key=rank, reverse=True)[:2]
            for r in finalists:
                angle,t2,t6,t7,_ = r['params']
                for angle8 in (75,80,85):
                    route_trial(angle,t2,t6,t7,angle8,tuple(r['speed']),0,200000,1,r['bias'],r['pulse_us'])
            # Include the newly successful low-bias pulses in exit search;
            # the earlier refinement range was based on pre-lap-gate data.
            for bias,pulse in ((10,100000),(10,350000),(15,200000)):
                for t6 in (0.5,1,2,3):
                    for t7 in (0.5,1,2,3,4,5):
                        route_trial(90,4,t6,t7,90,(185,100,95,225),0,200000,1,bias,pulse)
            # Re-evaluate final corner after the low-bias exit trials.
            exit_candidates = sorted((r for r in trials if r.get('partial')
                and r['prefix'] >= 7 and len(r['metrics']['ordered_marker_visits']) >= 7
                and not r['failed']),key=rank,reverse=True)[:2]
            for r in exit_candidates:
                angle,t2,t6,t7,_ = r['params']
                for angle8 in (75,80,85):
                    route_trial(angle,t2,t6,t7,angle8,tuple(r['speed']),0,200000,1,r['bias'],r['pulse_us'])
            stable = [r for r in trials if r['valid'] and
                r['metrics']['fraction_chassis_over_6px_from_line'] == 0]
            fastest = min(stable,key=lambda r:r['metrics']['duration_s']) if stable else None
            report = {'fastest_stable': fastest, 'best': max(trials,key=rank), 'trials': trials,
                      'full_passes': sum(r['valid'] for r in trials)}
            (ROOT / 'simulation/output/route_timing_optimization.json').write_text(json.dumps(report,indent=2))
            print('ROUTE OPT BEST', json.dumps(report['best']))

            # Fixed, independently reproducible R-course stress matrix. No
            # scenario-specific tuning: every candidate uses one firmware build
            # configuration across all perturbations. Keep the successful
            # timer-only baseline even when an experimental anchor is faster.
            cases = {
                'nominal': {},
                'lateral_m4': {'HOST_START_LATERAL_MM': '-4'},
                'lateral_p4': {'HOST_START_LATERAL_MM': '4'},
                'heading_m3': {'HOST_START_HEADING_DEG': '-3'},
                'heading_p3': {'HOST_START_HEADING_DEG': '3'},
                'spacing22': {'HOST_SENSOR_CENTER_SPACING_MM': '22'},
                'spacing26': {'HOST_SENSOR_CENTER_SPACING_MM': '26'},
                'footprint1': {'HOST_SENSOR_FOOTPRINT_PX': '1'},
                'footprint5': {'HOST_SENSOR_FOOTPRINT_PX': '5'},
            }
            # These are pinned replay candidates, not settings selected on a
            # particular test condition at runtime. New color anchors use T2
            # as a delay from qualified blue-to-black, not from event 1.
            candidates = [
                ('timer_fastest', 0, (90,4,3,3,80), 25, 350000, 0),
                ('timer_footprint', 0, (90,4,3,5,80), 25, 350000, 0),
                ('timer_low_bias', 0, (90,4,2,1,85), 10, 350000, 0),
                ('color_heading', 1, (90,0.3,2,4,75), 25, 350000, 0),
                ('color_footprint', 1, (90,0.5,3,2,80), 25, 350000, 0),
                ('color_spacing', 1, (90,0.1,2,4,75), 25, 350000, 0),
                ('color_lateral', 1, (90,0.5,4,5,80), 25, 350000, 0),
                ('color_footprint_gap100ms', 1, (90,0.5,3,2,80), 25, 350000, 100000),
                ('color_lateral_gap100ms', 1, (90,0.5,4,5,80), 25, 350000, 100000),
            ]
            common_branch = {
                'ROUTE_CROSS_BASE_CAP_DPS': '85',
                'ROUTE_T2_BRANCH_BIAS_DPS': '-20.0f',
                'ROUTE_T2_BRANCH_MAX_US': '350000U',
            }
            candidate_options = {
                'branch_rejoin': dict(common_branch, ROUTE_RECOVERY_OPPOSITE_REJOIN='1',
                                      ROUTE_LAP_MIN_DEG='300.0f'),
                'branch_yaw_anchor': dict(common_branch, ROUTE_LAP_ARM_ON_BLUE='1',
                                         ROUTE_LAP_MIN_DEG='280.0f', ROUTE_LAP_MIN_MM='1400.0f'),
            }
            candidates += [
                ('branch_rejoin', 1, (90,0.3,3,2,65), 25, 350000, 100000),
                ('branch_yaw_anchor', 1, (90,0.3,3,2,65), 25, 350000, 100000),
            ]

            def stress_matrix(candidate_list, scenario_list):
                results = []
                for label, anchor, params, bias, pulse, gap_us in candidate_list:
                    options = candidate_options.get(label, {})
                    case_rows = {}
                    for name, perturbation in scenario_list.items():
                        row = route_trial(*params, partial=1, bias=bias, pulse_us=pulse,
                                          anchor=anchor, case=name, perturbation=perturbation,
                                          gap_us=gap_us, options=options,
                                          variant=label if options else None)
                        case_rows[name] = row
                    failures = [name for name, row in case_rows.items() if not row['strict_pass']]
                    results.append(dict(candidate=label, anchor=anchor, params=params,
                                        bias=bias, pulse_us=pulse, gap_us=gap_us, options=options,
                                        passes=len(scenario_list)-len(failures), cases=len(scenario_list),
                                        failures=failures, robust_pass=not failures,
                                        nominal_pass=case_rows['nominal']['strict_pass'] if 'nominal' in case_rows else None,
                                        results=case_rows))
                return results

            def write_stress_report(filename, results):
                (ROOT / 'simulation/output' / filename).write_text(json.dumps(results, indent=2) + chr(10))
                print(filename, json.dumps([
                    {k:v for k,v in result.items() if k != 'results'} for result in results]))

            robustness = stress_matrix(candidates, cases)
            write_stress_report('r_course_robustness.json', robustness)
            assert robustness[0]['nominal_pass'], 'Known successful R-course baseline regressed'
            improved = next(r for r in robustness if r['candidate'] == 'branch_rejoin')
            assert improved['nominal_pass'] and improved['passes'] >= 7, 'Branch/rejoin stress regression'

            # Untuned extra perturbations, including paired start errors.
            # Report independently; not a gate or a real-world tolerance guarantee.
            holdout_cases = {}
            for name, value in [('m2', '-2'), ('p2', '2'), ('m6', '-6'), ('p6', '6')]:
                holdout_cases['lateral_' + name] = {'HOST_START_LATERAL_MM': value}
            for name, value in [('m1_5', '-1.5'), ('p1_5', '1.5'), ('m5', '-5'), ('p5', '5')]:
                holdout_cases['heading_' + name] = {'HOST_START_HEADING_DEG': value}
            for value in (23, 25):
                holdout_cases[f'spacing{value}'] = {'HOST_SENSOR_CENTER_SPACING_MM': str(value)}
            for lateral in (-4, 4):
                for heading in (-3, 3):
                    name = f"combined_{'m4' if lateral < 0 else 'p4'}_{'m3' if heading < 0 else 'p3'}"
                    holdout_cases[name] = {'HOST_START_LATERAL_MM': str(lateral),
                                           'HOST_START_HEADING_DEG': str(heading)}
            holdout_candidates = [c for c in candidates if c[0] in
                                  ('color_footprint_gap100ms', 'branch_rejoin', 'branch_yaw_anchor')]
            write_stress_report('r_course_holdout.json', stress_matrix(holdout_candidates, holdout_cases))

            # Sweep only the right-route event-5 assist distance. The ordinary
            # line feedback, blue polarity, PID gains, sensor model and route
            # are unchanged. The default 250 mm run above is the baseline.
            exit_sweep = {'250': json.loads(
                (baseline_output / 'ordered_route_firmware_summary.json').read_text())}
            for assist_mm in (150, 200, 300):
                obj = inc / f'firmware_right_exit_{assist_mm}mm.o'
                subprocess.run([
                    'cc', '-std=c11', '-Werror=implicit-function-declaration',
                    f'-DBLUE_BRANCH_RIGHT_EXIT_ASSIST_MM={assist_mm}.0f',
                    '-I', str(inc), '-I', str(HOST), '-I', str(APP),
                    '-c', str(APP / 'PID_Line_Tracer_V2.c'), '-o', str(obj),
                ], check=True)
                variant_exe = inc / f'host_right_exit_{assist_mm}mm'
                subprocess.run([
                    'cc', '-std=c11', '-I', str(HOST), str(HOST / 'host_spike.c'),
                    str(obj), '-lm', '-o', str(variant_exe),
                ], check=True)
                variant_output = ROOT / f'simulation/output/ordered_route_firmware_exit_{assist_mm}mm'
                subprocess.run([
                    sys.executable, str(ordered_runner), str(variant_exe),
                    str(ppm), str(course), str(ordered_route),
                    str(ordered_route_dir), str(variant_output),
                ], check=True, timeout=420)
                exit_sweep[str(assist_mm)] = json.loads(
                    (variant_output / 'ordered_route_firmware_summary.json').read_text())

            # Sweep a bounded heading-hold target at the first-pass right exit.
            # Line PID remains active; odometry only biases the heading toward
            # the lower connector during the first 210 mm after blue event 3.
            for heading_target_deg in (18, 23, 28):
                obj = inc / f'firmware_right_exit_heading_target_{heading_target_deg}.o'
                subprocess.run([
                    'cc', '-std=c11', '-Werror=implicit-function-declaration',
                    '-DBLUE_BRANCH_RIGHT_EXIT_POLARITY=-1.0f',
                    '-DBLUE_BRANCH_RIGHT_EXIT_ASSIST_MM=210.0f',
                    f'-DBLUE_BRANCH_RIGHT_EXIT_HEADING_TARGET_DEG={heading_target_deg}.0f',
                    '-I', str(inc), '-I', str(HOST), '-I', str(APP),
                    '-c', str(APP / 'PID_Line_Tracer_V2.c'), '-o', str(obj),
                ], check=True)
                variant_exe = inc / f'host_right_exit_heading_target_{heading_target_deg}'
                subprocess.run([
                    'cc', '-std=c11', '-I', str(HOST), str(HOST / 'host_spike.c'),
                    str(obj), '-lm', '-o', str(variant_exe),
                ], check=True)
                variant_output = ROOT / f'simulation/output/ordered_route_firmware_exit_heading_target_{heading_target_deg}'
                subprocess.run([
                    sys.executable, str(ordered_runner), str(variant_exe),
                    str(ppm), str(course), str(ordered_route),
                    str(ordered_route_dir), str(variant_output),
                ], check=True, timeout=420)
                exit_sweep[f'210_opposite_heading_target_{heading_target_deg}'] = json.loads(
                    (variant_output / 'ordered_route_firmware_summary.json').read_text())
            # Blend the heading command with live line PID at the merged
            # junction. Sensor feedback remains present in every candidate.
            for blend in (0.60, 0.75, 0.90):
                blend_tag = int(round(blend * 100))
                obj = inc / f'firmware_right_exit_blend_{blend_tag}.o'
                subprocess.run([
                    'cc', '-std=c11', '-Werror=implicit-function-declaration',
                    '-DBLUE_BRANCH_RIGHT_EXIT_POLARITY=-1.0f',
                    '-DBLUE_BRANCH_RIGHT_EXIT_ASSIST_MM=210.0f',
                    '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_TARGET_DEG=23.0f',
                    f'-DBLUE_BRANCH_RIGHT_EXIT_HEADING_BLEND={blend:.2f}f',
                    '-I', str(inc), '-I', str(HOST), '-I', str(APP),
                    '-c', str(APP / 'PID_Line_Tracer_V2.c'), '-o', str(obj),
                ], check=True)
                variant_exe = inc / f'host_right_exit_blend_{blend_tag}'
                subprocess.run([
                    'cc', '-std=c11', '-I', str(HOST), str(HOST / 'host_spike.c'),
                    str(obj), '-lm', '-o', str(variant_exe),
                ], check=True)
                variant_output = ROOT / f'simulation/output/ordered_route_firmware_exit_blend_{blend_tag}'
                subprocess.run([
                    sys.executable, str(ordered_runner), str(variant_exe),
                    str(ppm), str(course), str(ordered_route),
                    str(ordered_route_dir), str(variant_output),
                ], check=True, timeout=420)
                exit_sweep[f'210_opposite_heading_23_blend_{blend_tag}'] = json.loads(
                    (variant_output / 'ordered_route_firmware_summary.json').read_text())
            # Refine the event-3 assist distance while retaining normal
            # event 4+ branch handling. Test 190/200/210/220 mm at the
            # previously promising 23 degree, 75% heading blend.
            for assist_mm in (190, 200, 210, 220):
                obj = inc / f'firmware_right_exit_refine_distance_{assist_mm}.o'
                subprocess.run([
                    'cc', '-std=c11', '-Werror=implicit-function-declaration',
                    '-DBLUE_BRANCH_RIGHT_EXIT_POLARITY=-1.0f',
                    f'-DBLUE_BRANCH_RIGHT_EXIT_ASSIST_MM={assist_mm}.0f',
                    '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_TARGET_DEG=23.0f',
                    '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_BLEND=0.75f',
                    '-I', str(inc), '-I', str(HOST), '-I', str(APP),
                    '-c', str(APP / 'PID_Line_Tracer_V2.c'), '-o', str(obj),
                ], check=True)
                variant_exe = inc / f'host_right_exit_refine_distance_{assist_mm}'
                subprocess.run([
                    'cc', '-std=c11', '-I', str(HOST), str(HOST / 'host_spike.c'),
                    str(obj), '-lm', '-o', str(variant_exe),
                ], check=True)
                variant_output = ROOT / f'simulation/output/ordered_route_firmware_exit_refine_distance_{assist_mm}'
                subprocess.run([
                    sys.executable, str(ordered_runner), str(variant_exe),
                    str(ppm), str(course), str(ordered_route),
                    str(ordered_route_dir), str(variant_output),
                ], check=True, timeout=420)
                exit_sweep[f'blend75_heading23_{assist_mm}mm'] = json.loads(
                    (variant_output / 'ordered_route_firmware_summary.json').read_text())
            # Fine sweep around the only passing 23 degree heading.
            for heading_target_deg in (22.0, 22.5, 23.0, 23.5, 24.0):
                obj = inc / f'firmware_right_exit_refine_{str(heading_target_deg).replace(chr(46), chr(95))}.o'
                subprocess.run([
                    'cc', '-std=c11', '-Werror=implicit-function-declaration',
                    '-DBLUE_BRANCH_RIGHT_EXIT_POLARITY=-1.0f',
                    '-DBLUE_BRANCH_RIGHT_EXIT_ASSIST_MM=210.0f',
                    f'-DBLUE_BRANCH_RIGHT_EXIT_HEADING_TARGET_DEG={heading_target_deg}f',
                    '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_BLEND=0.75f',
                    '-I', str(inc), '-I', str(HOST), '-I', str(APP),
                    '-c', str(APP / 'PID_Line_Tracer_V2.c'), '-o', str(obj),
                ], check=True)
                variant_exe = inc / f'host_right_exit_refine_{str(heading_target_deg).replace(chr(46), chr(95))}'
                subprocess.run([
                    'cc', '-std=c11', '-I', str(HOST), str(HOST / 'host_spike.c'),
                    str(obj), '-lm', '-o', str(variant_exe),
                ], check=True)
                variant_output = ROOT / f'simulation/output/ordered_route_firmware_exit_refine_{str(heading_target_deg).replace(chr(46), chr(95))}'
                subprocess.run([
                    sys.executable, str(ordered_runner), str(variant_exe),
                    str(ppm), str(course), str(ordered_route),
                    str(ordered_route_dir), str(variant_output),
                ], check=True, timeout=420)
                exit_sweep[f'blend75_heading{heading_target_deg}_210mm'] = json.loads(
                    (variant_output / 'ordered_route_firmware_summary.json').read_text())

            # Test whether re-triggering later blue marks pulls the robot away
            # from the already-selected 6->7 exit. Lock out subsequent blue
            # junction assists after the first-pass right-exit event (event 3).
            # Keep the passing event-3 heading/assist settings unchanged.
            obj = inc / 'firmware_right_exit_blue_lockout.o'
            subprocess.run([
                'cc', '-std=c11', '-Werror=implicit-function-declaration',
                '-DBLUE_BRANCH_RIGHT_EXIT_POLARITY=-1.0f',
                '-DBLUE_BRANCH_RIGHT_EXIT_ASSIST_MM=210.0f',
                '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_TARGET_DEG=23.0f',
                '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_BLEND=0.75f',
                '-DBLUE_BRANCH_RIGHT_EXIT_EVENT_LOCKOUT=1',
                '-I', str(inc), '-I', str(HOST), '-I', str(APP),
                '-c', str(APP / 'PID_Line_Tracer_V2.c'), '-o', str(obj),
            ], check=True)
            variant_exe = inc / 'host_right_exit_blue_lockout'
            subprocess.run([
                'cc', '-std=c11', '-I', str(HOST), str(HOST / 'host_spike.c'),
                str(obj), '-lm', '-o', str(variant_exe),
            ], check=True)
            variant_output = ROOT / 'simulation/output/ordered_route_firmware_blue_lockout'
            subprocess.run([
                sys.executable, str(ordered_runner), str(variant_exe),
                str(ppm), str(course), str(ordered_route),
                str(ordered_route_dir), str(variant_output),
            ], check=True, timeout=420)
            exit_sweep['blue_event_lockout_after_right_exit'] = json.loads(
                (variant_output / 'ordered_route_firmware_summary.json').read_text())

            # Isolate the next blue junction after the 6->7 exit. Event 6 is
            # the candidate marker-8 branch cue: suppress only its feed-forward
            # steering, while leaving line PID and later blue events enabled.
            obj = inc / 'firmware_right_event6_no_steer.o'
            subprocess.run([
                'cc', '-std=c11', '-Werror=implicit-function-declaration',
                '-DBLUE_BRANCH_RIGHT_EXIT_POLARITY=-1.0f',
                '-DBLUE_BRANCH_RIGHT_EXIT_ASSIST_MM=210.0f',
                '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_TARGET_DEG=23.0f',
                '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_BLEND=0.75f',
                '-DBLUE_BRANCH_RIGHT_EVENT6_DISABLE_STEER=1',
                '-I', str(inc), '-I', str(HOST), '-I', str(APP),
                '-c', str(APP / 'PID_Line_Tracer_V2.c'), '-o', str(obj),
            ], check=True)
            variant_exe = inc / 'host_right_event6_no_steer'
            subprocess.run([
                'cc', '-std=c11', '-I', str(HOST), str(HOST / 'host_spike.c'),
                str(obj), '-lm', '-o', str(variant_exe),
            ], check=True)
            variant_output = ROOT / 'simulation/output/ordered_route_firmware_event6_no_steer'
            subprocess.run([
                sys.executable, str(ordered_runner), str(variant_exe),
                str(ppm), str(course), str(ordered_route),
                str(ordered_route_dir), str(variant_output),
            ], check=True, timeout=420)
            exit_sweep['right_event6_no_steer'] = json.loads(
                (variant_output / 'ordered_route_firmware_summary.json').read_text())

            # Apply the same event-6 steering isolation to the mirrored left
            # route. The right-route setting remains identical to its passing
            # candidate so both routes are evaluated in one paired run.
            obj = inc / 'firmware_both_event6_no_steer.o'
            subprocess.run([
                'cc', '-std=c11', '-Werror=implicit-function-declaration',
                '-DBLUE_BRANCH_RIGHT_EXIT_POLARITY=-1.0f',
                '-DBLUE_BRANCH_RIGHT_EXIT_ASSIST_MM=210.0f',
                '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_TARGET_DEG=23.0f',
                '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_BLEND=0.75f',
                '-DBLUE_BRANCH_RIGHT_EVENT6_DISABLE_STEER=1',
                '-DBLUE_BRANCH_LEFT_EVENT6_DISABLE_STEER=1',
                '-I', str(inc), '-I', str(HOST), '-I', str(APP),
                '-c', str(APP / 'PID_Line_Tracer_V2.c'), '-o', str(obj),
            ], check=True)
            variant_exe = inc / 'host_both_event6_no_steer'
            subprocess.run([
                'cc', '-std=c11', '-I', str(HOST), str(HOST / 'host_spike.c'),
                str(obj), '-lm', '-o', str(variant_exe),
            ], check=True)
            variant_output = ROOT / 'simulation/output/ordered_route_firmware_both_event6_no_steer'
            subprocess.run([
                sys.executable, str(ordered_runner), str(variant_exe),
                str(ppm), str(course), str(ordered_route),
                str(ordered_route_dir), str(variant_output),
            ], check=True, timeout=420)
            exit_sweep['both_routes_event6_no_steer'] = json.loads(
                (variant_output / 'ordered_route_firmware_summary.json').read_text())

            # Candidate fix: event 3 selects the first exit; suppress only the
            # repeated event-4/5 steering that sends the robot around the small
            # loop again. Keep event 6 enabled for the later marker-8 exit.
            obj = inc / 'firmware_single_small_loop_lap.o'
            subprocess.run([
                'cc', '-std=c11', '-Werror=implicit-function-declaration',
                '-DBLUE_BRANCH_RIGHT_EXIT_POLARITY=-1.0f',
                '-DBLUE_BRANCH_RIGHT_EXIT_ASSIST_MM=210.0f',
                '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_TARGET_DEG=23.0f',
                '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_BLEND=0.75f',
                '-DBLUE_BRANCH_REPEAT_EVENT45_DISABLE_STEER=1',
                '-I', str(inc), '-I', str(HOST), '-I', str(APP),
                '-c', str(APP / 'PID_Line_Tracer_V2.c'), '-o', str(obj),
            ], check=True)
            variant_exe = inc / 'host_single_small_loop_lap'
            subprocess.run([
                'cc', '-std=c11', '-I', str(HOST), str(HOST / 'host_spike.c'),
                str(obj), '-lm', '-o', str(variant_exe),
            ], check=True)
            variant_output = ROOT / 'simulation/output/ordered_route_firmware_single_small_loop_lap'
            subprocess.run([
                sys.executable, str(ordered_runner), str(variant_exe),
                str(ppm), str(course), str(ordered_route),
                str(ordered_route_dir), str(variant_output),
            ], check=True, timeout=420)
            exit_sweep['single_small_loop_lap_event45_suppressed'] = json.loads(
                (variant_output / 'ordered_route_firmware_summary.json').read_text())

            # Test a true one-shot exit policy: event 3 makes the departure
            # choice; all later blue assists are suppressed so a missed exit
            # cannot be reinforced into another lap. Sweep the event-3 travel
            # window while keeping line PID active throughout.
            for assist_mm in (210, 250, 300, 350):
                obj = inc / f'firmware_one_shot_exit_{assist_mm}mm.o'
                subprocess.run([
                    'cc', '-std=c11', '-Werror=implicit-function-declaration',
                    '-DBLUE_BRANCH_RIGHT_EXIT_POLARITY=-1.0f',
                    f'-DBLUE_BRANCH_RIGHT_EXIT_ASSIST_MM={assist_mm}.0f',
                    '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_TARGET_DEG=23.0f',
                    '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_BLEND=0.75f',
                    '-DBLUE_BRANCH_AFTER_EVENT3_DISABLE_STEER=1',
                    '-I', str(inc), '-I', str(HOST), '-I', str(APP),
                    '-c', str(APP / 'PID_Line_Tracer_V2.c'), '-o', str(obj),
                ], check=True)
                variant_exe = inc / f'host_one_shot_exit_{assist_mm}mm'
                subprocess.run([
                    'cc', '-std=c11', '-I', str(HOST), str(HOST / 'host_spike.c'),
                    str(obj), '-lm', '-o', str(variant_exe),
                ], check=True)
                variant_output = ROOT / f'simulation/output/ordered_route_firmware_one_shot_exit_{assist_mm}mm'
                subprocess.run([
                    sys.executable, str(ordered_runner), str(variant_exe),
                    str(ppm), str(course), str(ordered_route),
                    str(ordered_route_dir), str(variant_output),
                ], check=True, timeout=420)
                exit_sweep[f'one_shot_exit_{assist_mm}mm'] = json.loads(
                    (variant_output / 'ordered_route_firmware_summary.json').read_text())

            # The one-shot experiment shows the right route can exit at
            # 250-300 mm, while the mirrored left route stalls at marker 6.
            # Sweep left event-3 assist distance and polarity independently;
            # keep right at 300 mm and suppress later blue steering.
            for left_mm in (120, 180, 240, 300):
                for left_polarity in (1, -1):
                    obj = inc / f'firmware_left_exit_{left_mm}mm_pol{left_polarity}.o'
                    subprocess.run([
                        'cc', '-std=c11', '-Werror=implicit-function-declaration',
                        '-DBLUE_BRANCH_RIGHT_EXIT_POLARITY=-1.0f',
                        '-DBLUE_BRANCH_RIGHT_EXIT_ASSIST_MM=300.0f',
                        f'-DBLUE_BRANCH_LEFT_EXIT_ASSIST_MM={left_mm}.0f',
                        f'-DBLUE_BRANCH_LEFT_EXIT_POLARITY={left_polarity}.0f',
                        '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_TARGET_DEG=23.0f',
                        '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_BLEND=0.75f',
                        '-DBLUE_BRANCH_AFTER_EVENT3_DISABLE_STEER=1',
                        '-I', str(inc), '-I', str(HOST), '-I', str(APP),
                        '-c', str(APP / 'PID_Line_Tracer_V2.c'), '-o', str(obj),
                    ], check=True)
                    variant_exe = inc / f'host_left_exit_{left_mm}mm_pol{left_polarity}'
                    subprocess.run([
                        'cc', '-std=c11', '-I', str(HOST), str(HOST / 'host_spike.c'),
                        str(obj), '-lm', '-o', str(variant_exe),
                    ], check=True)
                    variant_output = ROOT / f'simulation/output/ordered_route_firmware_left_exit_{left_mm}mm_pol{left_polarity}'
                    subprocess.run([
                        sys.executable, str(ordered_runner), str(variant_exe),
                        str(ppm), str(course), str(ordered_route),
                        str(ordered_route_dir), str(variant_output),
                    ], check=True, timeout=420)
                    exit_sweep[f'left_exit_{left_mm}mm_pol{left_polarity}'] = json.loads(
                        (variant_output / 'ordered_route_firmware_summary.json').read_text())

            # Left route reached the goal only when event-3 polarity was
            # reversed, but the trajectory still orbited the small loop.
            # Apply the mirrored absolute-heading hold (-23 deg) at event 3,
            # matching the successful right-route strategy. Sweep nearby
            # target headings and exit distances to avoid overfitting.
            for left_mm in (250, 300):
                for left_heading in (18, 23, 28):
                    obj = inc / f'firmware_left_heading_{left_mm}mm_{str(left_heading).replace(chr(45), "m")}deg.o'
                    subprocess.run([
                        'cc', '-std=c11', '-Werror=implicit-function-declaration',
                        '-DBLUE_BRANCH_RIGHT_EXIT_POLARITY=-1.0f',
                        '-DBLUE_BRANCH_RIGHT_EXIT_ASSIST_MM=300.0f',
                        f'-DBLUE_BRANCH_LEFT_EXIT_ASSIST_MM={left_mm}.0f',
                        '-DBLUE_BRANCH_LEFT_EXIT_POLARITY=-1.0f',
                        f'-DBLUE_BRANCH_LEFT_EXIT_HEADING_TARGET_DEG={left_heading}.0f',
                        '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_TARGET_DEG=23.0f',
                        '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_BLEND=0.75f',
                        '-DBLUE_BRANCH_AFTER_EVENT3_DISABLE_STEER=1',
                        '-I', str(inc), '-I', str(HOST), '-I', str(APP),
                        '-c', str(APP / 'PID_Line_Tracer_V2.c'), '-o', str(obj),
                    ], check=True)
                    variant_exe = inc / f'host_left_heading_{left_mm}mm_{left_heading}deg'
                    subprocess.run([
                        'cc', '-std=c11', '-I', str(HOST), str(HOST / 'host_spike.c'),
                        str(obj), '-lm', '-o', str(variant_exe),
                    ], check=True)
                    variant_output = ROOT / f'simulation/output/ordered_route_firmware_left_heading_{left_mm}mm_{left_heading}deg'
                    subprocess.run([
                        sys.executable, str(ordered_runner), str(variant_exe),
                        str(ppm), str(course), str(ordered_route),
                        str(ordered_route_dir), str(variant_output),
                    ], check=True, timeout=420)
                    exit_sweep[f'left_heading_{left_mm}mm_{left_heading}deg'] = json.loads(
                        (variant_output / 'ordered_route_firmware_summary.json').read_text())

            # Extend the first-pass heading hold far enough to clear the
            # small-loop junction. Earlier 250-300 mm trials reached markers
            # 7-9 but wound around the small loop ~3.2 turns; marker order
            # alone is not sufficient. Sweep longer holds on both mirrored
            # routes and record small_loop_revolutions / single_lap.
            for assist_mm in (500, 700, 900, 1100):
                obj = inc / f'firmware_long_exit_hold_{assist_mm}mm.o'
                subprocess.run([
                    'cc', '-std=c11', '-Werror=implicit-function-declaration',
                    '-DBLUE_BRANCH_RIGHT_EXIT_POLARITY=-1.0f',
                    f'-DBLUE_BRANCH_RIGHT_EXIT_ASSIST_MM={assist_mm}.0f',
                    f'-DBLUE_BRANCH_LEFT_EXIT_ASSIST_MM={assist_mm}.0f',
                    '-DBLUE_BRANCH_LEFT_EXIT_POLARITY=-1.0f',
                    '-DBLUE_BRANCH_LEFT_EXIT_HEADING_TARGET_DEG=28.0f',
                    '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_TARGET_DEG=23.0f',
                    '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_BLEND=0.75f',
                    '-DBLUE_BRANCH_AFTER_EVENT3_DISABLE_STEER=1',
                    '-I', str(inc), '-I', str(HOST), '-I', str(APP),
                    '-c', str(APP / 'PID_Line_Tracer_V2.c'), '-o', str(obj),
                ], check=True)
                variant_exe = inc / f'host_long_exit_hold_{assist_mm}mm'
                subprocess.run([
                    'cc', '-std=c11', '-I', str(HOST), str(HOST / 'host_spike.c'),
                    str(obj), '-lm', '-o', str(variant_exe),
                ], check=True)
                variant_output = ROOT / f'simulation/output/ordered_route_firmware_long_exit_hold_{assist_mm}mm'
                subprocess.run([
                    sys.executable, str(ordered_runner), str(variant_exe),
                    str(ppm), str(course), str(ordered_route),
                    str(ordered_route_dir), str(variant_output),
                ], check=True, timeout=420)
                exit_sweep[f'long_exit_hold_{assist_mm}mm'] = json.loads(
                    (variant_output / 'ordered_route_firmware_summary.json').read_text())

            # Physical-crossing boundary swap: retain the original edge while
            # crossing the stripe. Switch only after the opposite edge is
            # observed stably, not at an arbitrary odometry distance.
            obj = inc / 'firmware_boundary_swap_confirmed.o'
            subprocess.run([
                'cc', '-std=c11', '-Werror=implicit-function-declaration',
                '-DBLUE_BRANCH_RIGHT_EXIT_POLARITY=-1.0f',
                '-DBLUE_BRANCH_RIGHT_EXIT_ASSIST_MM=300.0f',
                '-DBLUE_BRANCH_LEFT_EXIT_ASSIST_MM=300.0f',
                '-DBLUE_BRANCH_LEFT_EXIT_POLARITY=-1.0f',
                '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_TARGET_DEG=23.0f',
                '-DBLUE_BRANCH_LEFT_EXIT_HEADING_TARGET_DEG=23.0f',
                '-DBLUE_BRANCH_RIGHT_EXIT_HEADING_BLEND=0.75f',
                '-DBLUE_BRANCH_AFTER_EVENT3_DISABLE_STEER=1',
                '-DBLUE_BRANCH_EXIT_SWAP_ON_OPPOSITE=1',
                '-I', str(inc), '-I', str(HOST), '-I', str(APP),
                '-c', str(APP / 'PID_Line_Tracer_V2.c'), '-o', str(obj),
            ], check=True)
            variant_exe = inc / 'host_boundary_swap_confirmed'
            subprocess.run([
                'cc', '-std=c11', '-I', str(HOST), str(HOST / 'host_spike.c'),
                str(obj), '-lm', '-o', str(variant_exe),
            ], check=True)
            variant_output = ROOT / 'simulation/output/ordered_route_firmware_boundary_swap_confirmed'
            subprocess.run([
                sys.executable, str(ordered_runner), str(variant_exe),
                str(ppm), str(course), str(ordered_route),
                str(ordered_route_dir), str(variant_output),
            ], check=True, timeout=420)
            exit_sweep['boundary_swap_confirmed'] = json.loads(
                (variant_output / 'ordered_route_firmware_summary.json').read_text())
            for route_name in ('left_route', 'right_route'):
                log_path = variant_output / f'{route_name}_firmware.log'
                exit_sweep['boundary_swap_confirmed'][route_name]['boundary_swap_count'] = (
                    log_path.read_text().count('BOUNDARY SWAP CONFIRMED'))

            # Robustness sweep for the paired candidate. Vary sensor center
            # spacing and footprint while preserving the same firmware build.
            geometry_cases = ((20, 3), (24, 1), (24, 5), (20, 5))
            for spacing_mm, footprint_px in geometry_cases:
                geometry_output = ROOT / (
                    f'simulation/output/ordered_route_firmware_geometry_'
                    f'{spacing_mm}mm_{footprint_px}px')
                geometry_env = os.environ.copy()
                geometry_env['HOST_SENSOR_CENTER_SPACING_MM'] = str(spacing_mm)
                geometry_env['HOST_SENSOR_FOOTPRINT_PX'] = str(footprint_px)
                subprocess.run([
                    sys.executable, str(ordered_runner), str(variant_exe),
                    str(ppm), str(course), str(ordered_route),
                    str(ordered_route_dir), str(geometry_output),
                ], check=True, timeout=420, env=geometry_env)
                exit_sweep[f'geometry_{spacing_mm}mm_{footprint_px}px'] = json.loads(
                    (geometry_output / 'ordered_route_firmware_summary.json').read_text())

            compact = {}
            for assist_mm, routes in exit_sweep.items():
                item = routes['right_route']
                marker7 = next((m for m in item['marker_diagnostics'] if m['marker'] == 7), {})
                marker8 = next((m for m in item['marker_diagnostics'] if m['marker'] == 8), {})
                marker9 = next((m for m in item['marker_diagnostics'] if m['marker'] == 9), {})
                post7 = item.get('post_marker7_diagnostics', {})
                marker8_after7 = post7.get('8', {})
                marker9_after7 = post7.get('9', {})
                compact[assist_mm] = {
                    'ordered_markers': [m['marker'] for m in item['ordered_marker_visits']],
                    'marker7_closest_distance_px': marker7.get('closest_distance_px'),
                    'marker7_closest_time_s': marker7.get('closest_time_s'),
                    'marker8_closest_distance_px': marker8.get('closest_distance_px'),
                    'marker8_closest_time_s': marker8.get('closest_time_s'),
                    'marker9_closest_distance_px': marker9.get('closest_distance_px'),
                    'marker9_closest_time_s': marker9.get('closest_time_s'),
                    'marker8_after7_closest_distance_px': marker8_after7.get('closest_distance_px'),
                    'marker8_after7_closest_time_s': marker8_after7.get('closest_time_s'),
                    'marker8_after7_ordered_hit': marker8_after7.get('ordered_hit'),
                    'marker9_after7_closest_distance_px': marker9_after7.get('closest_distance_px'),
                    'marker9_after7_closest_time_s': marker9_after7.get('closest_time_s'),
                    'marker9_after7_ordered_hit': marker9_after7.get('ordered_hit'),
                    'marker_6_to_7_travel_px': item.get('marker_6_to_7_travel_px'),
                    'line_lost': item['line_lost'],
                    'p95_distance_to_course_line_px': item['p95_distance_to_course_line_px'],
                    'max_distance_to_course_line_px': item['max_distance_to_course_line_px'],
                    'fraction_chassis_over_4px_from_line': item['fraction_chassis_over_4px_from_line'],
                    'final_route_progress_fraction': item['final_route_progress_fraction'],
                    'duration_s': item['duration_s'],
                }
            # Test the opposite branch-turn sign at the same first-pass event
            # over several bounded assist distances. This isolates whether the
            # branch sign is right but the hold/assist window is too short.
            for assist_mm in (180, 190, 210, 220):
                obj = inc / f'firmware_right_exit_opposite_{assist_mm}mm.o'
                subprocess.run([
                    'cc', '-std=c11', '-Werror=implicit-function-declaration',
                    '-DBLUE_BRANCH_RIGHT_EXIT_POLARITY=-1.0f',
                    f'-DBLUE_BRANCH_RIGHT_EXIT_ASSIST_MM={assist_mm}.0f',
                    '-I', str(inc), '-I', str(HOST), '-I', str(APP),
                    '-c', str(APP / 'PID_Line_Tracer_V2.c'), '-o', str(obj),
                ], check=True)
                variant_exe = inc / f'host_right_exit_opposite_{assist_mm}mm'
                subprocess.run([
                    'cc', '-std=c11', '-I', str(HOST), str(HOST / 'host_spike.c'),
                    str(obj), '-lm', '-o', str(variant_exe),
                ], check=True)
                variant_output = ROOT / f'simulation/output/ordered_route_firmware_exit_opposite_{assist_mm}mm'
                subprocess.run([
                    sys.executable, str(ordered_runner), str(variant_exe),
                    str(ppm), str(course), str(ordered_route),
                    str(ordered_route_dir), str(variant_output),
                ], check=True, timeout=420)
                exit_sweep[f'{assist_mm}_opposite'] = json.loads(
                    (variant_output / 'ordered_route_firmware_summary.json').read_text())

            compact = {}
            for assist_mm, routes in exit_sweep.items():
                item = routes['right_route']
                marker7 = next((m for m in item['marker_diagnostics'] if m['marker'] == 7), {})
                compact[assist_mm] = {
                    'ordered_markers': [m['marker'] for m in item['ordered_marker_visits']],
                    'marker7_closest_distance_px': marker7.get('closest_distance_px'),
                    'marker7_closest_time_s': marker7.get('closest_time_s'),
                    'line_lost': item['line_lost'],
                    'p95_distance_to_course_line_px': item['p95_distance_to_course_line_px'],
                    'max_distance_to_course_line_px': item['max_distance_to_course_line_px'],
                    'fraction_chassis_over_4px_from_line': item['fraction_chassis_over_4px_from_line'],
                    'fraction_chassis_over_6px_from_line': item['fraction_chassis_over_6px_from_line'],
                    'final_route_progress_fraction': item['final_route_progress_fraction'],
                    'duration_s': item['duration_s'],
                }
            (ROOT / 'simulation/output/right_exit_assist_sweep.json').write_text(
                json.dumps(compact, indent=2) + chr(10))
            post7_report = {
                key: {
                    'markers': value['ordered_markers'],
                    'marker8_after7_distance_px': value.get('marker8_after7_closest_distance_px'),
                    'marker8_after7_hit': value.get('marker8_after7_ordered_hit'),
                    'marker9_after7_distance_px': value.get('marker9_after7_closest_distance_px'),
                    'marker9_after7_hit': value.get('marker9_after7_ordered_hit'),
                    'line_lost': value['line_lost'],
                    'max_line_distance_px': value['max_distance_to_course_line_px'],
                }
                for key, value in compact.items()
            }
            (ROOT / 'simulation/output/right_exit_post7_report.json').write_text(
                json.dumps(post7_report, indent=2) + chr(10))
            print('RIGHT EXIT ASSIST DISTANCE AND POLARITY SWEEP', json.dumps(compact, indent=2))
            print('RIGHT EXIT POST-MARKER-7 REPORT', json.dumps(post7_report, indent=2))
            return
        print("COMPETITION NOT RUN: missing original course PNG")
        long = subprocess.run([str(exe), 'run', 'plant', 'long'], check=True, timeout=10, capture_output=True, text=True)
        traces = [line.removeprefix('TRACE,') for line in long.stdout.splitlines() if line.startswith('TRACE,')]
        out = ROOT / 'simulation/output'
        out.mkdir(parents=True, exist_ok=True)
        (out / 'firmware_trajectory.csv').write_text('time_us,x_mm,y_mm,heading_rad,left_dps,right_dps\n' + '\n'.join(traces) + '\n')
        print(long.stderr)
        print('HOST LONG TRACE', len(traces), traces[-1])
        import sys, math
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
