#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "Post_Line_Trace_LR.c"
static uint32_t clock_us;
static char captured[100000];
static size_t captured_len;
static bool force_cancel;
static bool serial_fail;
static bool dark;
static int32_t left_count,right_count;
static pup_motor_t motor_l,motor_r;
static pup_device_t color_l,color_r,fs;
int dly_tsk(uint32_t us){clock_us+=us;return 0;}
uint32_t fch_hrt(void){return clock_us;}
void syslog(unsigned level,const char *fmt,...){(void)level;(void)fmt;}
int pup_motor_brake(pup_motor_t *m){(void)m;return 0;}
int pup_motor_set_speed(pup_motor_t *m,int32_t speed){(void)m;(void)speed;return 0;}
int32_t pup_motor_get_count(pup_motor_t *m){return m==&motor_l?left_count:right_count;}
int32_t pup_motor_get_speed(pup_motor_t *m){(void)m;return 10;}
bool pup_force_sensor_touched(pup_device_t *p){(void)p;return force_cancel;}
int hub_button_is_pressed(hub_button_t *b){*b=0;return 0;}
void hub_imu_get_angular_velocity(float *x){x[0]=x[1]=0;x[2]=.1f;}
pup_color_rgb_t pup_color_sensor_rgb(pup_device_t *s){
    clock_us+=200;
    return dark ? (pup_color_rgb_t){200,200,200} :
        (s==&color_l?(pup_color_rgb_t){850,850,850}:(pup_color_rgb_t){740,740,740});
}
void hub_display_char(char c){(void)c;}
ER_UINT serial_wri_dat(int port,const char *buf,unsigned len){
    assert(port==2);assert(len<=32);
    if(serial_fail)return -1;
    if(len>13)len=13; // force short writes
    assert(captured_len+len<sizeof captured);
    memcpy(captured+captured_len,buf,len);captured_len+=len;captured[captured_len]=0;
    return len;
}
int main(void){
    ml=&motor_l;mr=&motor_r;cs[0]=&color_l;cs[1]=&color_r;force=&fs;
    assert(!post_color_chroma(89.,17.,59.3)); // dark near-neutral
    assert(post_color_chroma(250.,120.,59.3));
    assert(fabs(post_fused_rate(1.,0.,0.,0.))<1e-9);
    assert(fabs(post_fused_rate(4.,0.,0.,0.)-0.)<1e-9);
    assert(fabs(post_fused_rate(20.,0.,0.,0.)-20.)<1e-9);
    assert(fabs(post_fused_rate(4.,0.,10.,10.)-3.)<1e-9);
    post_log_start(&post_log,0);last_hrt=clock_us;post_elapsed_us=0;
    last_side=1;last_forward=55;memcpy(last_white,white,sizeof white);memcpy(last_black,black,sizeof black);
    post_log_event(&post_log,PL_X_MEASURE,0,0,0,0,0,0,0);
    Observation o={0};
    for(int i=0;i<100;i++){
        dark=i>=30&&i<50;left_count++;right_count++;
        assert(hardware_sample(24,0,&o));
        assert(o.sample_time_valid);
        assert(fabs(o.sample_t[0]-o.t-.0001)<1e-8);
        assert(fabs(o.sample_t[1]-o.t-.0003)<1e-8);
    }
    assert(captured_len==0); // No USB output in control
    fprintf(stderr,"slow=%u wave=%u gap=%u\n",post_log.slow_count,post_log.wave_count,post_log.wave_max_gap_us);assert(post_log.slow_count==11&&post_log.wave_count==52);
    assert(post_log.wave[0].left_offset_us==100&&post_log.wave[0].right_offset_us==300);
    assert(post_log.wave_max_gap_us==10000);
    post_log_finish(&post_log);last_result.reason="complete";last_result.x=4;last_result.y=3;
    serial_fail=true;assert(!export_post_log());
    serial_fail=false;post_export_section=2;assert(export_post_log());
    assert(strstr(captured,"POST_WAVE_BEGIN")&&!strstr(captured,"POST_DATA_BEGIN"));
    captured_len=0;captured[0]=0;post_export_section=0;assert(export_post_log());
    assert(strstr(captured,"POST_DATA_BEGIN")&&strstr(captured,"POST_WAVE_BEGIN")&&strstr(captured,"POST_EXPORT_END"));
    assert(post_log.wave_count==52);
    fputs(captured,stdout);
}
