#ifndef COLOR_SENSOR_LED_PAIR_TEST_H
#define COLOR_SENSOR_LED_PAIR_TEST_H

#include <kernel.h>

#define MAIN_PRIORITY 5
#ifndef STACK_SIZE
#define STACK_SIZE 4096
#endif

#ifndef TOPPERS_MACRO_ONLY
extern void Main(intptr_t exinf);
#endif

#endif
