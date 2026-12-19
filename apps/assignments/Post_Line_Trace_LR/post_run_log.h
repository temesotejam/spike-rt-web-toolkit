#ifndef POST_RUN_LOG_H
#define POST_RUN_LOG_H
/* RAM-only, bounded logger; no device/USB calls. Controller samples are reused.
 * The caller owns storage and supplies the common run-clock offset, so standalone
 * and future front->post integration need not reset the competition timeline.
 * Compile-time capacities are independently configurable for the final link map. */
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#ifndef POST_LOG_SLOW_CAPACITY
#ifdef POST_LOG_INTEGRATED
/* One shared log for both phases, not an additional full front buffer.
 * 270 s covers the 228.48 s longest run of the 148-case reference matrix. */
#define POST_LOG_SLOW_CAPACITY 2700u
#else
#define POST_LOG_SLOW_CAPACITY 1800u
#endif
#endif
#ifndef POST_LOG_WAVE_CAPACITY
#define POST_LOG_WAVE_CAPACITY 2400u
#endif
#ifndef POST_LOG_EVENT_CAPACITY
#define POST_LOG_EVENT_CAPACITY 256u
#endif
#define POST_LOG_PRE 16u
#define POST_LOG_TAIL 16u
#define POST_LOG_SLOW_US 100000u

typedef struct {
    uint32_t t_us;
    uint16_t rgb[2][3];
    int16_t count_l, count_r, yaw_x10, gyro_x10, bias_x100;
    int16_t cmd_v_x10, cmd_w_x10, speed_l, speed_r;
    uint16_t scan_id;
    uint8_t phase,x,y,retry;
} PostSlowRecord;

typedef struct {
    uint32_t t_us;
    uint16_t rgb[2][3];
    int16_t enc_x2, yaw_x10;
    uint16_t scan_id, left_offset_us, right_offset_us;
} PostWaveRecord;

typedef struct {
    uint32_t t_us;
    int16_t delta_ms, angle_mdeg, bias_x100;
    uint16_t scan_id;
    uint8_t phase,x,y,retry;
} PostEventRecord;

typedef enum {
    PL_IDLE,PL_ENTRY,PL_RED1,PL_PIVOT180,PL_REVERSE,PL_RED2,PL_PIVOT_GRID,
    PL_X_MEASURE,PL_X_REMEASURE,PL_Y_MEASURE,PL_GYRO,PL_ACCEPT,
    PL_RETRY_BACK,PL_RETRY_ALIGN,PL_RECOVERY_BACK,PL_SHIFT_TURN,
    PL_SHIFT_INTERIOR,PL_SHIFT_RESTORE,PL_BACK_COLUMN,PL_PIVOT_GOAL,
    PL_BACK_GOAL,PL_COMPLETE,PL_FRONT,PL_OTHER
} PostPhase;

static const char *const post_phase_names[] = {
    "idle","entry_trace","red1_stopped","pivot180","reverse_trace","red2_stopped","pivot90_grid",
    "x_measure","x_remeasure","y_measure","gyro_recalibrated","cross_accepted",
    "retry_back","retry_align","entry_recovery_back","entry_shift_turn",
    "entry_shift_interior","entry_shift_restore","back_into_goal_column","pivot90_goal",
    "back_into_goal","complete","front_trace","other"
};
static inline PostPhase post_phase_id(const char *name) {
    for(unsigned i=0;i<PL_OTHER;i++) if(strcmp(post_phase_names[i],name)==0) return (PostPhase)i;
    return PL_OTHER;
}

typedef struct {
    PostSlowRecord slow[POST_LOG_SLOW_CAPACITY];
    PostWaveRecord wave[POST_LOG_WAVE_CAPACITY];
    PostEventRecord events[POST_LOG_EVENT_CAPACITY];
    PostWaveRecord pre[POST_LOG_PRE];
    uint32_t slow_count,slow_write,slow_total,wave_count,wave_dropped,event_count,event_dropped;
    uint32_t time_offset_us,next_slow_us,last_us,wave_max_gap_us,wave_gap_count;
    uint16_t scan_id;
    uint8_t phase,x,y,retry,pre_count,pre_write,tail;
    bool running,valid,scanning,window;
} PostRunLog;

static inline void post_log_start(PostRunLog *l,uint32_t offset_us) {
    /* No bulk clear of sample buffers; indices invalidate old rows. */
    l->slow_count=l->slow_write=l->slow_total=l->wave_count=l->wave_dropped=0;
    l->event_count=l->event_dropped=0;
    l->time_offset_us=offset_us;l->next_slow_us=0;l->last_us=0;
    l->wave_max_gap_us=l->wave_gap_count=0;
    l->scan_id=0;l->phase=PL_IDLE;l->x=l->y=l->retry=0;
    l->pre_count=l->pre_write=l->tail=0;
    l->running=l->valid=true;l->scanning=l->window=false;
}
/* Optional phase handoff for a single competition log. No samples or events
 * are cleared; the caller gives the new segment time origin on the original
 * run clock. Use post_log_start only once, at competition start. */
static inline bool post_log_resume(PostRunLog *l,uint32_t offset_us) {
    if(!l->valid||offset_us<l->time_offset_us+l->last_us)return false;
    l->time_offset_us=offset_us;l->last_us=0;l->next_slow_us=0;
    l->running=true;l->scanning=l->window=false;
    l->pre_count=l->pre_write=l->tail=0;
    return true;
}
static inline void post_log_end_window(PostRunLog *l) {
    l->window=false;l->pre_count=l->pre_write=l->tail=0;
}
static inline void post_log_event(PostRunLog *l,PostPhase phase,uint32_t local_us,
                                 int x,int y,int retry,int16_t delta_ms,
                                 int16_t angle_mdeg,int16_t bias_x100) {
    if(!l->running)return;
    /* Gyro refresh is an event, not a new motion phase. */
    if(phase!=PL_GYRO){
        l->phase=(uint8_t)phase;l->x=(uint8_t)x;l->y=(uint8_t)y;l->retry=(uint8_t)retry;
        l->scanning=phase==PL_X_MEASURE||phase==PL_X_REMEASURE||phase==PL_Y_MEASURE;
        post_log_end_window(l);
        if(l->scanning)l->scan_id++;
    }
    if(l->event_count>=POST_LOG_EVENT_CAPACITY){l->event_dropped++;return;}
    l->events[l->event_count++]=(PostEventRecord){
        .t_us=local_us+l->time_offset_us,.delta_ms=delta_ms,.angle_mdeg=angle_mdeg,
        .bias_x100=bias_x100,.scan_id=l->scan_id,.phase=(uint8_t)phase,
        .x=(uint8_t)x,.y=(uint8_t)y,.retry=(uint8_t)retry
    };
}
static inline void post_log_wave_append(PostRunLog *l,const PostWaveRecord *w,bool continuous) {
    if(l->wave_count>=POST_LOG_WAVE_CAPACITY){l->wave_dropped++;return;}
    /* Check actual intervals only inside a continuous capture, not between stripes. */
    if(l->wave_count && continuous){
        const PostWaveRecord *prev=&l->wave[l->wave_count-1];
        if(prev->scan_id==w->scan_id){
            uint32_t gap=w->t_us-prev->t_us;
            if(gap>l->wave_max_gap_us)l->wave_max_gap_us=gap;
            if(gap>15000u)l->wave_gap_count++;
        }
    }
    l->wave[l->wave_count++]=*w;
}
static inline void post_log_sample(PostRunLog *l,PostSlowRecord s,PostWaveRecord w,
                                  bool forward_scan,bool dark_trigger) {
    if(!l->running)return;
    uint32_t local_us=s.t_us;l->last_us=local_us;
    s.t_us+=l->time_offset_us;w.t_us=s.t_us;
    s.scan_id=w.scan_id=l->scan_id;
    s.phase=l->phase;s.x=l->x;s.y=l->y;s.retry=l->retry;
    if(local_us>=l->next_slow_us){
        l->slow[l->slow_write]=s;
        l->slow_write=(l->slow_write+1u)%POST_LOG_SLOW_CAPACITY;
        if(l->slow_count<POST_LOG_SLOW_CAPACITY)l->slow_count++;
        l->slow_total++;
        l->next_slow_us=local_us-local_us%POST_LOG_SLOW_US+POST_LOG_SLOW_US;
    }
    if(!l->scanning||(!forward_scan&&!l->window)){post_log_end_window(l);return;}
    // Keep an already-open tail during braking but never trigger a new one there.
    if(!forward_scan)dark_trigger=false;
    if(dark_trigger){
        if(!l->window){
            /* Flush real preceding samples; never synthesize samples. */
            unsigned start=(l->pre_write+POST_LOG_PRE-l->pre_count)%POST_LOG_PRE;
            for(unsigned i=0;i<l->pre_count;i++)post_log_wave_append(l,&l->pre[(start+i)%POST_LOG_PRE],i!=0);
            bool continuous=l->pre_count!=0;
            l->pre_count=l->pre_write=0;
            post_log_wave_append(l,&w,continuous);
        }else post_log_wave_append(l,&w,true);
        l->window=true;l->tail=POST_LOG_TAIL;
    }else if(l->window){
        post_log_wave_append(l,&w,true);
        if(l->tail&&--l->tail==0)post_log_end_window(l);
    }else{
        l->pre[l->pre_write]=w;l->pre_write=(l->pre_write+1u)%POST_LOG_PRE;
        if(l->pre_count<POST_LOG_PRE)l->pre_count++;
    }
}
static inline void post_log_finish(PostRunLog *l) {
    l->running=false;l->scanning=false;post_log_end_window(l);
}
static inline const PostSlowRecord *post_log_slow_at(const PostRunLog *l,uint32_t index) {
    uint32_t start=l->slow_count==POST_LOG_SLOW_CAPACITY?l->slow_write:0u;
    return &l->slow[(start+index)%POST_LOG_SLOW_CAPACITY];
}
#endif
