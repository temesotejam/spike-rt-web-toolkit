/* Export actual front firmware CSV under short writes and an injected error. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "PID_Line_Tracer_V2_G_Field.c"
static uint32_t clock_us;
static char capture[400000];
static size_t used, fail_at;
int dly_tsk(uint32_t us){clock_us+=us;return 0;}
uint32_t fch_hrt(void){return clock_us;}
bool pup_force_sensor_touched(pup_device_t *p){(void)p;return false;}
void hub_display_char(char c){(void)c;}
void syslog(unsigned level,const char *fmt,...){(void)level;(void)fmt;}
ER_UINT serial_wri_dat(int port,const char *buf,unsigned len){
    assert(port==2 && len<=48U);
    if(fail_at && used>=fail_at)return -1;
    if(len>13)len=13;
    assert(used+len<sizeof capture);
    memcpy(capture+used,buf,len);used+=len;capture[used]=0;
    return (ER_UINT)len;
}
int main(void){
    pup_device_t force={0};
    latest_run_valid=true;run_log_count=629;run_log_total_samples=629;
    for(uint32_t i=0;i<run_log_count;i++){
        run_log[i].elapsed_ms=100*i;
        run_log[i].rgb_left_r=42;run_log[i].rgb_left_g=46;run_log[i].rgb_left_b=51;
        run_log[i].rgb_right_r=707;run_log[i].rgb_right_g=750;run_log[i].rgb_right_b=774;
        run_log[i].normalized_left_x10=0;run_log[i].normalized_right_x10=943;
    }
    fail_at=4096;assert(!export_latest_data(&force));assert(!csv_write_ok);
    assert(run_log_count==629);
    fail_at=0;used=0;assert(!export_latest_data(&force));assert(csv_write_ok);
    assert(strstr(capture,"# EXPORT_COMPLETE,rows=629\r\n"));
    fputs(capture,stdout);
}
