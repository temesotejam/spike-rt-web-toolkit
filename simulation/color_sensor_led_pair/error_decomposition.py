#!/usr/bin/env python3
"""Isolated error decomposition for maimai-style LED ON/OFF RGB pairs.

This is a deterministic analytical stress model, not a measured LEGO 45605 model.
It separates (1) spatial surface change during the ON/OFF interval,
(2) ambient-light change during that interval, and (3) total correction error.
"""
from __future__ import annotations
import argparse, csv, json, math
from pathlib import Path

CHANNELS = ("R", "G", "B")
# Illustrative normalized RGB reflectance, deliberately simple and explicit.
WHITE = (820.0, 820.0, 820.0)
BLACK = (90.0, 90.0, 90.0)
AMBIENT_BASE = (80.0, 80.0, 80.0)
AMBIENT_AMPLITUDE = (35.0, 35.0, 35.0)


def surface_rgb(kind: str, x_mm: float, edge_mm: float, transition_mm: float = 1.5):
    if kind == "white":
        return WHITE
    if kind == "black":
        return BLACK
    # White for x < edge, black for x >= edge; smooth optical footprint.
    q = 1.0 / (1.0 + math.exp(max(-60.0, min(60.0, (x_mm-edge_mm)/transition_mm))))
    return tuple(BLACK[i] + (WHITE[i]-BLACK[i])*q for i in range(3))


def ambient_rgb(t_s: float, frequency_hz: float, phase_rad: float):
    if frequency_hz <= 0:
        return AMBIENT_BASE
    wave = math.sin(2.0*math.pi*frequency_hz*t_s + phase_rad)
    return tuple(AMBIENT_BASE[i] + AMBIENT_AMPLITUDE[i]*wave for i in range(3))


def one_pair(kind: str, x0: float, speed_mm_s: float, dt_s: float,
             frequency_hz: float, phase_rad: float):
    s_on = surface_rgb(kind, x0, 0.0)
    s_off = surface_rgb(kind, x0 + speed_mm_s*dt_s, 0.0)
    a_on = ambient_rgb(0.0, frequency_hz, phase_rad)
    a_off = ambient_rgb(dt_s, frequency_hz, phase_rad)
    on = tuple(s_on[i] + a_on[i] for i in range(3))
    off = a_off
    corrected = tuple(on[i] - off[i] for i in range(3))
    spatial = tuple(s_on[i] - s_off[i] for i in range(3))
    ambient = tuple(a_on[i] - a_off[i] for i in range(3))
    total = tuple(corrected[i] - s_on[i] for i in range(3))
    return s_on, corrected, spatial, ambient, total


def rms(values):
    return math.sqrt(sum(v*v for v in values)/len(values)) if values else 0.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--output", default="out/error-decomposition")
    ap.add_argument("--speeds", type=float, nargs="+", default=[40.0, 55.0, 70.0])
    ap.add_argument("--frequencies", type=float, nargs="+", default=[0.0, 50.0, 60.0, 100.0, 120.0])
    ap.add_argument("--dt-ms", type=float, default=10.0)
    ap.add_argument("--phases", type=int, default=72)
    ap.add_argument("--edge-positions", type=float, nargs="+", default=[-5,-3,-1,0,1,3,5])
    args = ap.parse_args()
    out = Path(args.output); out.mkdir(parents=True, exist_ok=True)
    dt = args.dt_ms/1000.0
    rows=[]
    for speed in args.speeds:
        for freq in args.frequencies:
            for kind in ("white","black","boundary"):
                starts = [0.0] if kind != "boundary" else args.edge_positions
                for x0 in starts:
                    phase_rows=[]
                    for k in range(args.phases):
                        phase=2.0*math.pi*k/args.phases
                        s,c,sp,am,to=one_pair(kind,x0,speed,dt,freq,phase)
                        phase_rows.append((s,c,sp,am,to))
                    for metric_idx, metric in enumerate(("spatial","ambient","total")):
                        channel_values={ch:[] for ch in CHANNELS}
                        for item in phase_rows:
                            vals=item[2+metric_idx]
                            for ch,val in zip(CHANNELS,vals):
                                channel_values[ch].append(val)
                        flat=[v for vs in channel_values.values() for v in vs]
                        rows.append({
                            "speed_mm_s":speed,"pair_interval_ms":args.dt_ms,
                            "flicker_hz":freq,"surface":kind,"start_x_mm":x0,
                            "metric":metric,
                            "rms_rgb":rms(flat),
                            "mae_rgb":sum(abs(v) for v in flat)/len(flat),
                            "max_abs_rgb":max(abs(v) for v in flat),
                            "rms_r":rms(channel_values["R"]),
                            "rms_g":rms(channel_values["G"]),
                            "rms_b":rms(channel_values["B"]),
                        })
    with (out/"error_decomposition.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    summary={
        "model":"illustrative analytical model; not measured 45605 response",
        "pair_interval_ms":args.dt_ms,
        "phases_per_frequency":args.phases,
        "assumptions":{
            "white_rgb":WHITE,"black_rgb":BLACK,"ambient_base_rgb":AMBIENT_BASE,
            "ambient_sine_amplitude_rgb":AMBIENT_AMPLITUDE,
            "boundary_transition_mm":1.5,
            "off_sample_position":"x_on + speed_mm_s * pair_interval_s",
            "off_sample_time":"pair_interval_s",
            "correction":"(surface_on + ambient_on) - ambient_off",
        },
        "rows":len(rows),
        "csv":"error_decomposition.csv",
    }
    (out/"summary.json").write_text(json.dumps(summary,indent=2))
    print(json.dumps(summary,indent=2))

if __name__ == "__main__":
    main()
