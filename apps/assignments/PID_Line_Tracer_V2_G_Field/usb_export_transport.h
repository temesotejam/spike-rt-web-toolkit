#ifndef USB_EXPORT_TRANSPORT_H
#define USB_EXPORT_TRANSPORT_H
/* USB CDC queue is shared with LogTask. The worker owns its private chunk
 * until serial_wri_dat returns. A blocked worker is never killed while it
 * may hold a driver semaphore. No transfer is performed while driving. */
#include <string.h>
#define USB_EXPORT_CHUNK 32U
#define USB_EXPORT_QUEUE_LIMIT 0U
#define USB_EXPORT_TIMEOUT_US 5000000U
#define USB_EXPORT_POLL_US 10000U
#define USB_EXPORT_RECOVER_POLLS 20U
typedef bool (*usb_export_cancel_fn)(void);
typedef enum { USB_E_NONE=0, USB_E_CANCEL=1, USB_E_QUEUE=2,
    USB_E_WORKER=3, USB_E_PORT=4, USB_E_WRITE=5, USB_E_FORMAT=6 } usb_export_error_t;
static usb_export_error_t usb_export_error;
#if !defined(HOST_SPIKE_H) || defined(USB_EXPORT_TEST_REAL)
static volatile bool usb_worker_busy;
static volatile ER_UINT usb_worker_result;
static char usb_worker_buffer[USB_EXPORT_CHUNK];
static uint_t usb_worker_length;

void usb_export_task(intptr_t exinf)
{
    (void)exinf;
    usb_worker_result=serial_wri_dat(2,usb_worker_buffer,usb_worker_length);
    usb_worker_busy=false;
    ext_tsk();
}
static bool usb_export_abandon(usb_export_cancel_fn cancel)
{
    /* Retry release-wait for a bounded period, including on the next D export.
       Never overwrite abandoned bytes or reset the shared serial port. */
    for(unsigned i=0; usb_worker_busy && i<USB_EXPORT_RECOVER_POLLS; ++i){
        (void)rel_wai(USB_EXPORT_TASK);
        dly_tsk(USB_EXPORT_POLL_US);
        if(cancel && cancel())break;
    }
    return !usb_worker_busy;
}
static bool usb_export_drain(usb_export_cancel_fn cancel)
{
    const uint32_t start=(uint32_t)fch_hrt();
    for(;;){
        if(cancel && cancel()){usb_export_error=USB_E_CANCEL;return false;}
        T_SERIAL_RPOR status;
        if(serial_ref_por(2,&status)!=E_OK){usb_export_error=USB_E_PORT;return false;}
        if(status.wricnt<=USB_EXPORT_QUEUE_LIMIT)return true;
        if((uint32_t)((uint32_t)fch_hrt()-start)>=USB_EXPORT_TIMEOUT_US){
            usb_export_error=USB_E_QUEUE;return false;
        }
        dly_tsk(USB_EXPORT_POLL_US);
    }
}
static bool usb_export_begin(usb_export_cancel_fn cancel)
{
    usb_export_error=USB_E_NONE;
    if(cancel && cancel()){usb_export_error=USB_E_CANCEL;return false;}
    if(usb_worker_busy && !usb_export_abandon(cancel)){
        usb_export_error=(cancel&&cancel())?USB_E_CANCEL:USB_E_WORKER;return false;
    }
    return usb_export_drain(cancel);
}
static ER_UINT usb_export_write(const char *data,uint_t length,usb_export_cancel_fn cancel)
{
    if(!length || length>USB_EXPORT_CHUNK){usb_export_error=USB_E_FORMAT;return -1;}
    if(usb_worker_busy){usb_export_error=USB_E_WORKER;return -1;}
    /* Let the preceding packet leave the software queue before submitting
       another one. A blocking host or disconnected cable gets five seconds
       to recover; this avoids piling up chunks on CDC backpressure. */
    if(!usb_export_drain(cancel))return -1;
    const uint32_t start=(uint32_t)fch_hrt();
    memcpy(usb_worker_buffer,data,length);
    usb_worker_length=length;
    usb_worker_result=-1;
    usb_worker_busy=true;
    if(act_tsk(USB_EXPORT_TASK)!=E_OK){
        usb_worker_busy=false;usb_export_error=USB_E_WORKER;return -1;
    }
    while(usb_worker_busy){
        bool cancelled=cancel && cancel();
        if(cancelled || (uint32_t)((uint32_t)fch_hrt()-start)>=USB_EXPORT_TIMEOUT_US){
            usb_export_error=cancelled?USB_E_CANCEL:USB_E_WORKER;
            (void)usb_export_abandon(NULL);return -1;
        }
        dly_tsk(USB_EXPORT_POLL_US);
    }
    ER_UINT result=usb_worker_result;
    if(result<=0 || (uint_t)result>length){usb_export_error=USB_E_WRITE;return -1;}
    return result;
}
#else
/* Existing motion/CSV host mocks have no RTOS scheduler. */
static bool usb_export_begin(usb_export_cancel_fn cancel)
{ usb_export_error=USB_E_NONE; if(cancel&&cancel()){usb_export_error=USB_E_CANCEL;return false;}return true; }
static bool usb_export_drain(usb_export_cancel_fn cancel)
{ if(cancel&&cancel()){usb_export_error=USB_E_CANCEL;return false;}return true; }
static ER_UINT usb_export_write(const char *data,uint_t length,usb_export_cancel_fn cancel)
{
    if(cancel&&cancel()){usb_export_error=USB_E_CANCEL;return -1;}
    ER_UINT n=serial_wri_dat(2,data,length);
    if(n<=0||(uint_t)n>length)usb_export_error=USB_E_WRITE;
    return n;
}
#endif
#endif
