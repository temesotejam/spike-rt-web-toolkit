#ifndef PID_LINE_TRACER_V2_G_FIELD_H
#define PID_LINE_TRACER_V2_G_FIELD_H

#include <kernel.h>

#define MAIN_PRIORITY 5
#define IMU_PRIORITY 4

#define FIELD_MAIN_STACK_SIZE 6144

#ifndef STACK_SIZE
#define STACK_SIZE 4096
#endif

#ifndef TOPPERS_MACRO_ONLY
extern void Main(intptr_t exinf);
extern void control_tick_handler(intptr_t exinf);
extern void imu_tick_handler(intptr_t exinf);
extern void imu_sampler_task(intptr_t exinf);
extern void usb_export_task(intptr_t exinf);
#endif

#endif
