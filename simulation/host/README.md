# Host harness implementation contract

Compile the original PID_Line_Tracer_V2.c, not a rewritten controller.
Host-only headers and functions must never enter the firmware build.

Stage 1: generate forwarding headers for kernel, syslog, serial and spike APIs;
compile and link the original source against a host adapter.
Stage 2: run Main with scripted menu/force input and virtual monotonic time.
Stage 3: connect wheel commands, encoder counts, RGB and gyro to a closed-loop plant.
Stage 4: compare baseline and disturbed trajectories with identical seeds.

Host timing is a model, not a TOPPERS scheduler emulation. Keep IMU timing,
braking dynamics, sensor geometry and reflectance assumptions explicit.
Test run termination and CSV retention separately from course completion.
