/* Real transport code with deterministic fake RTOS scheduling and CDC fault injection. */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stddef.h>
typedef unsigned int uint_t;
typedef int ER_UINT;
typedef struct {uint_t reacnt,wricnt;} T_SERIAL_RPOR;
#define E_OK 0
#define USB_EXPORT_TASK 11
#define USB_EXPORT_TEST_REAL 1
static uint32_t now;
static bool pending, blocked, sticky, full, cancel_flag, port_error;
static uint32_t drain_at;
static unsigned releases, actual_writes;
static uint32_t cancel_at;
static ER_UINT serial_wri_dat(int port,const char *p,uint_t len);
static int serial_ref_por(int port,T_SERIAL_RPOR *out);
static int act_tsk(int id);
static int rel_wai(int id);
static int dly_tsk(uint32_t us);
static uint32_t fch_hrt(void);
static void ext_tsk(void);
#include "../../apps/assignments/PID_Line_Tracer_V2_G_Field/usb_export_transport.h"
static ER_UINT serial_wri_dat(int port,const char *p,uint_t len){
    assert(port==2 && len<=32 && p[0]=='x');actual_writes++;return (ER_UINT)(len>7?7:len);
}
static int serial_ref_por(int port,T_SERIAL_RPOR *out){assert(port==2);if(port_error)return -1;out->wricnt=full&&(!drain_at||now<drain_at)?256:0;return E_OK;}
static int act_tsk(int id){assert(id==USB_EXPORT_TASK && !pending);pending=true;return E_OK;}
static int rel_wai(int id){
    assert(id==USB_EXPORT_TASK);++releases;
    if(!sticky){pending=false;usb_worker_result=-1;usb_worker_busy=false;}
    return E_OK;
}
static int dly_tsk(uint32_t us){
    now+=us;
    if(pending && !blocked){pending=false;usb_export_task(0);}
    if(cancel_at && now>=cancel_at)cancel_flag=true;
    return E_OK;
}
static uint32_t fch_hrt(void){return now;}
static void ext_tsk(void){}
static bool cancel(void){return cancel_flag;}
int main(void){
    char data[32]="xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx";
    assert(usb_export_begin(cancel));assert(usb_export_write(data,31,cancel)==7);assert(actual_writes==1);
    full=true;drain_at=now+3000000U;assert(usb_export_write(data,31,cancel)==7);assert(now>=drain_at);drain_at=0;full=false;
    uint32_t t=now;full=true;
    assert(usb_export_write(data,31,cancel)<0);
    assert(now-t<=USB_EXPORT_TIMEOUT_US+USB_EXPORT_POLL_US && !usb_worker_busy && !pending && usb_export_error==USB_E_QUEUE);
    full=false;blocked=true;t=now;
    assert(usb_export_write(data,31,cancel)<0);
    assert(now-t<=USB_EXPORT_TIMEOUT_US+USB_EXPORT_RECOVER_POLLS*USB_EXPORT_POLL_US);
    assert(releases && !usb_worker_busy);
    blocked=false;assert(usb_export_write(data,31,cancel)==7);
    blocked=true;t=now;sticky=true;cancel_at=now+50000;
    assert(usb_export_write(data,31,cancel)<0 && usb_worker_busy);
    assert(now-t<=50000U+USB_EXPORT_RECOVER_POLLS*USB_EXPORT_POLL_US);
    cancel_flag=false;cancel_at=0;t=now;
    assert(usb_export_write("different",9,cancel)<0 && now==t && usb_worker_buffer[0]=='x');
    /* Later recovery: the stale private chunk may finish, but it cannot corrupt a retry. */
    assert(!usb_export_begin(cancel) && usb_export_error==USB_E_WORKER);
    sticky=false;blocked=false;
    assert(usb_export_begin(cancel) && !usb_worker_busy && usb_export_write(data,31,cancel)==7);
    port_error=true;assert(!usb_export_begin(cancel) && usb_export_error==USB_E_PORT);port_error=false;
    full=true;assert(!usb_export_drain(cancel) && usb_export_error==USB_E_QUEUE);full=false;
    assert(usb_export_begin(cancel));
    puts("bounded USB transport: short write, full queue, blocked worker, cancellation, quarantine, retry PASS");
}
