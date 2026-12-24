#ifndef USB_EXPORT_TRANSPORT_H
#define USB_EXPORT_TRANSPORT_H
/* USB CDC send buffering is 256 B in the app CDL, shared with LogTask.
 * serial_wri_dat can wait indefinitely. Only the dedicated worker calls it.
 * Main retains the source records and can abandon a chunk even if the worker
 * has not returned. The worker's private buffer is never reused while busy.
 * rel_wai is a supported escape from TOPPERS serial semaphore waits;
 * it does not terminate a task that may hold a driver resource.
 */
#include <string.h>
#define USB_EXPORT_CHUNK 32U
#define USB_EXPORT_QUEUE_LIMIT 32U
#define USB_EXPORT_TIMEOUT_US 2000000U
#define USB_EXPORT_POLL_US 10000U
#define USB_EXPORT_RECOVER_POLLS 20U

typedef bool (*usb_export_cancel_fn)(void);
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
static void usb_export_abandon(void)
{
    /* A timed-out driver may not be waiting at this exact instant.
       Retry release-wait for a short, bounded period; never ter_tsk. */
    for(unsigned i=0; usb_worker_busy && i<USB_EXPORT_RECOVER_POLLS; ++i){
        (void)rel_wai(USB_EXPORT_TASK);
        dly_tsk(USB_EXPORT_POLL_US);
    }
}
static ER_UINT usb_export_write(const char *data,uint_t length,usb_export_cancel_fn cancel)
{
    if(!length || length>USB_EXPORT_CHUNK || usb_worker_busy)return -1;
    const uint32_t start=(uint32_t)fch_hrt();
    for(;;){
        T_SERIAL_RPOR status;
        if(cancel && cancel())return -1;
        if(serial_ref_por(2,&status)!=E_OK)return -1;
        if(status.wricnt<=USB_EXPORT_QUEUE_LIMIT)break;
        if((uint32_t)((uint32_t)fch_hrt()-start)>=USB_EXPORT_TIMEOUT_US)return -1;
        dly_tsk(USB_EXPORT_POLL_US);
    }
    memcpy(usb_worker_buffer,data,length);
    usb_worker_length=length;
    usb_worker_result=-1;
    usb_worker_busy=true;
    if(act_tsk(USB_EXPORT_TASK)!=E_OK){
        usb_worker_busy=false;return -1;
    }
    /* Main is higher priority than the worker; yield while it performs I/O. */
    while(usb_worker_busy){
        if((cancel && cancel()) ||
           (uint32_t)((uint32_t)fch_hrt()-start)>=USB_EXPORT_TIMEOUT_US){
            usb_export_abandon();return -1;
        }
        dly_tsk(USB_EXPORT_POLL_US);
    }
    ER_UINT result=usb_worker_result;
    return result>0 && (uint_t)result<=length?result:-1;
}
#else
/* Existing motion/CSV host mocks are synchronous and have no RTOS scheduler. */
static ER_UINT usb_export_write(const char *data,uint_t length,usb_export_cancel_fn cancel)
{
    if(cancel && cancel())return -1;
    return serial_wri_dat(2,data,length);
}
#endif
#endif
