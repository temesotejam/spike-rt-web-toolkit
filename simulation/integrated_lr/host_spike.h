#ifndef HOST_SPIKE_H
#define HOST_SPIKE_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
typedef unsigned int uint_t;
typedef int ER_UINT;
typedef int pbio_error_t;
typedef int hub_button_t;
typedef struct { int port; } pup_device_t;
typedef struct { int port; } pup_motor_t;
typedef struct { uint16_t r,g,b; } pup_color_rgb_t;
enum { E_OK=0, PBIO_SUCCESS=0, PBIO_PORT_ID_A=0, PBIO_PORT_ID_B=1, PBIO_PORT_ID_C=2, PBIO_PORT_ID_D=3, PBIO_PORT_ID_E=4, PUP_DIRECTION_CLOCKWISE=0, PUP_DIRECTION_COUNTERCLOCKWISE=1, HUB_BUTTON_LEFT=1, HUB_BUTTON_CENTER=2, HUB_BUTTON_RIGHT=4, PBIO_COLOR_GREEN=1, PBIO_COLOR_BLUE, PBIO_COLOR_ORANGE, PBIO_COLOR_YELLOW, PBIO_COLOR_RED, SEM_CONTROL_TICK=1, SEM_IMU_TICK=2, CYC_CONTROL_TICK=1, CYC_IMU_TICK=2, IMU_TASK=2, LOG_ERROR=3, LOG_WARNING=4, LOG_NOTICE=5 };
int act_tsk(int); int ter_tsk(int); int sta_cyc(int); int stp_cyc(int);
int ini_sem(int); int wai_sem(int); int isig_sem(int);
int loc_cpu(void); int unl_cpu(void); int dly_tsk(uint32_t);
uint32_t fch_hrt(void); void ext_tsk(void);
void syslog(unsigned,const char *,...);
ER_UINT serial_wri_dat(int,const char *,unsigned);
pup_motor_t *pup_motor_get_device(int);
pbio_error_t pup_motor_setup(pup_motor_t *,int,bool);
pbio_error_t pup_motor_brake(pup_motor_t *);
pbio_error_t pup_motor_stop(pup_motor_t *);
pbio_error_t pup_motor_set_speed(pup_motor_t *,int32_t);
int32_t pup_motor_get_speed(pup_motor_t *);
int32_t pup_motor_get_count(pup_motor_t *);
bool pup_motor_is_stalled(pup_motor_t *);
pup_device_t *pup_color_sensor_get_device(int);
pup_color_rgb_t pup_color_sensor_rgb(pup_device_t *);
pup_device_t *pup_force_sensor_get_device(int);
bool pup_force_sensor_touched(pup_device_t *);
pbio_error_t hub_button_is_pressed(hub_button_t *);
uint16_t hub_battery_get_voltage(void);
uint16_t hub_battery_get_current(void);
void hub_display_char(char); void hub_display_number(int8_t);
void hub_light_off(void); void hub_light_on_color(int);
enum { SOUND_MANUAL_STOP = -1 };
void hub_speaker_play_tone(int,int); void hub_speaker_set_volume(int); void hub_speaker_stop(void);
pbio_error_t hub_imu_init(void);
void hub_imu_get_acceleration(float *);
void hub_imu_get_angular_velocity(float *);
#endif
