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
pbio_error_t hub_button_is_pressed(hub_button_t *p){*p=0;return PBIO_SUCCESS;}
void syslog(unsigned level,const char *fmt,...){(void)level;(void)fmt;}
ER_UINT serial_wri_dat(int port,const char *buf,unsigned len){
    assert(port==2 && len<=32U);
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
        run_log[i].battery_mv=(uint16_t)(7800-i%100);
        run_log[i].battery_ma=(uint16_t)(120+i%50);
        run_log[i].route_state=2;
        run_log[i].corner_count=1;
        run_log[i].gain_mode=0;
        run_log[i].corner_turning=(uint8_t)(i%2);
    }
    fail_at=4096;assert(!export_latest_data(&force));assert(!csv_write_ok);
    assert(run_log_count==629);
    assert(export_resume_page==1 && export_resume_valid && export_resume_row>0 && export_resume_row<100);
    uint32_t restart=export_resume_row;
    fail_at=0;used=0;export_selected_page=UINT32_MAX;
    assert(!export_latest_data(&force));assert(csv_write_ok);
    char header[120];snprintf(header,sizeof header,"# EXPORT_RANGE,start_row=%lu,end_row_exclusive=%lu,total=629",
        (unsigned long)restart,(unsigned long)(restart+100));
    assert(strstr(capture,header));assert(export_resume_row==restart+100);
    fail_at=0;used=0;export_selected_page=4;
    assert(!export_latest_data(&force));assert(csv_write_ok);
    assert(strstr(capture,"# EXPORT_RANGE,start_row=300,end_row_exclusive=400,total=629"));
    assert(strstr(capture,",7800,120,2,1,0,0\r\n"));
    assert(strstr(capture,"# EXPORT_COMPLETE,rows=100"));assert(export_resume_page==5);
    fail_at=0;used=0;export_selected_page=0;assert(!export_latest_data(&force));assert(csv_write_ok);
    assert(strstr(capture,"# EXPORT_COMPLETE,rows=629\r\n"));
    fputs(capture,stdout);
}
