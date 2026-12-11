/* Host-only adapter with provisional differential-drive plant. */
#include "host_spike.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <math.h>
static uint32_t clock_us;
static bool menu_seen, run_mode, returned, control_active;
static uint32_t control_start;
static unsigned nonzero_commands;
extern void Main(intptr_t);
static pup_motor_t motors[5];
static pup_device_t devices[5];
static int32_t commands[5];
static double velocity[5], encoder[5];
static bool plant_mode, long_mode;
static uint32_t next_trace, next_imu;
static bool imu_active, imu_dispatch, imu_token;
static unsigned imu_samples;
extern void imu_sampler_task(intptr_t);
static double yaw_dps;
static double x=0,y=12,heading=0;
static double line_distance(double sx,double sy){
    const double p[][2]={{0,0},{3000,0},{3000,-2100},{1000,-2100}};
    double best=1e30;
    for(int i=0;i<3;i++){
        double dx=p[i+1][0]-p[i][0],dy=p[i+1][1]-p[i][1];
        double t=((sx-p[i][0])*dx+(sy-p[i][1])*dy)/(dx*dx+dy*dy);
        t=fmax(0,fmin(1,t));
        best=fmin(best,hypot(sx-p[i][0]-t*dx,sy-p[i][1]-t*dy));
    }
    return best;
}
/* Measured motor time constant; speed/count units are degrees/s and degrees. */
static void advance(uint32_t us){
    while(us){uint32_t step=us>2500?2500:us;double dt=step*1e-6;
        for(int p=0;p<5;p++){double old=velocity[p];velocity[p]+=(commands[p]-old)*(1-exp(-dt/0.110773));encoder[p]+=(old+velocity[p])*0.5*dt;}
        if(plant_mode){
            double l=velocity[4]*3.141592653589793*88/360,r=velocity[0]*3.141592653589793*88/360;
            double w=(r-l)/144,v=(r+l)/2;
            yaw_dps=w*180/3.141592653589793;
            x+=v*cos(heading+w*dt/2)*dt;y+=v*sin(heading+w*dt/2)*dt;heading+=w*dt;
        }
        clock_us+=step;us-=step;
        if(imu_active && clock_us>=next_imu){imu_dispatch=true;imu_token=true;imu_sampler_task(0);imu_dispatch=false;imu_samples++;next_imu+=2500;}
        if(long_mode && control_active && clock_us>=next_trace){printf("TRACE,%u,%.3f,%.3f,%.6f,%.3f,%.3f\n",clock_us,x,y,heading,velocity[4],velocity[0]);next_trace=clock_us+100000;}
    }
}
int act_tsk(int id){(void)id;return E_OK;}
int ter_tsk(int id){(void)id;return E_OK;}
int sta_cyc(int id){if(id==CYC_IMU_TICK){imu_active=true;next_imu=clock_us+2500;}if(id==CYC_CONTROL_TICK){control_active=true;control_start=clock_us;}return E_OK;}
int stp_cyc(int id){if(id==CYC_IMU_TICK)imu_active=false;if(id==CYC_CONTROL_TICK)control_active=false;return E_OK;}
int ini_sem(int id){(void)id;return E_OK;}
int isig_sem(int id){(void)id;return E_OK;}
int wai_sem(int id){if(id==SEM_IMU_TICK && imu_dispatch){if(imu_token){imu_token=false;return E_OK;}return -1;}advance(id==SEM_IMU_TICK?2500:10000);return E_OK;}
int loc_cpu(void){return E_OK;}
int unl_cpu(void){return E_OK;}
int dly_tsk(uint32_t us){advance(us);return E_OK;}
uint32_t fch_hrt(void){return clock_us;}
void ext_tsk(void){if(!menu_seen || (run_mode && (!returned || !nonzero_commands))){fputs("HOST premature task exit\n",stderr);exit(1);} if(plant_mode)printf("HOST PLANT x=%.3f y=%.3f heading=%.6f\n",x,y,heading);printf("HOST IMU SAMPLES %u\n",imu_samples);puts("HOST MAIN MENU EXIT OK");exit(0);}
void syslog(unsigned level,const char *fmt,...){(void)level;va_list ap;va_start(ap,fmt);vfprintf(stderr,fmt,ap);va_end(ap);fputc('\n',stderr);}
ER_UINT serial_wri_dat(int id,const char *s,unsigned n){(void)id;return (ER_UINT)fwrite(s,1,n,stdout);}
pup_motor_t *pup_motor_get_device(int p){if(p<0||p>=5)return NULL;motors[p].port=p;return &motors[p];}
pbio_error_t pup_motor_setup(pup_motor_t *m,int dir,bool reset){(void)m;(void)dir;(void)reset;return PBIO_SUCCESS;}
pbio_error_t pup_motor_set_speed(pup_motor_t *m,int32_t v){commands[m->port]=v;if(v)nonzero_commands++;return PBIO_SUCCESS;}
pbio_error_t pup_motor_brake(pup_motor_t *m){return pup_motor_set_speed(m,0);}
pbio_error_t pup_motor_stop(pup_motor_t *m){return pup_motor_brake(m);}
int32_t pup_motor_get_speed(pup_motor_t *m){return (int32_t)lround(velocity[m->port]);}
int32_t pup_motor_get_count(pup_motor_t *m){return (int32_t)lround(encoder[m->port]);}
bool pup_motor_is_stalled(pup_motor_t *m){(void)m;return false;}
pup_device_t *pup_color_sensor_get_device(int p){if(p<0||p>=5)return NULL;devices[p].port=p;return &devices[p];}
pup_device_t *pup_force_sensor_get_device(int p){return pup_color_sensor_get_device(p);}
pup_color_rgb_t pup_color_sensor_rgb(pup_device_t *d){if(!plant_mode)return (pup_color_rgb_t){100,100,100};
    double lat=d->port==1?20:-20;
    double dist=line_distance(x+35*cos(heading)-lat*sin(heading),y+35*sin(heading)+lat*cos(heading));
    double norm=fmax(0,fmin(1,(dist-12)/10));
    double black=d->port==1?26.4:21.1,white=d->port==1?82.4:72.1;
    uint16_t rgb=(uint16_t)lround((black+(white-black)*norm)*1024/100);
    return (pup_color_rgb_t){rgb,rgb,rgb};}
bool pup_force_sensor_touched(pup_device_t *d){(void)d;if(!run_mode)return menu_seen;if(returned)return true;if(!control_active)return false;uint32_t t=clock_us-control_start;return (t>=200000 && t<400000)||(long_mode?(t>=60000000 && t<60200000):(t>=1200000 && t<1400000));}
pbio_error_t hub_button_is_pressed(hub_button_t *b){*b=(run_mode && !returned && !control_active && clock_us>=3100000 && clock_us<3300000)?HUB_BUTTON_CENTER:0;return PBIO_SUCCESS;}
uint16_t hub_battery_get_voltage(void){return 8000;}
void hub_display_char(char c){if(c=='L')menu_seen=true;if(c=='M')returned=true;}
void hub_display_number(int8_t n){(void)n;}
void hub_light_off(void){}
void hub_light_on_color(int c){(void)c;}
void hub_speaker_play_tone(int f,int ms){(void)f;(void)ms;}
void hub_speaker_set_volume(int v){(void)v;}
pbio_error_t hub_imu_init(void){return PBIO_SUCCESS;}
void hub_imu_get_acceleration(float *a){a[0]=a[1]=0;a[2]=9800;}
void hub_imu_get_angular_velocity(float *a){a[0]=a[1]=0;a[2]=(float)yaw_dps;}
int main(int argc,char **argv){(void)argv;run_mode=argc>1;plant_mode=argc>2;long_mode=argc>3;Main(0);fputs("HOST Main returned unexpectedly\n",stderr);return 1;}
