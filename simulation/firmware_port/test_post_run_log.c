/* Host unit test of RAM logging, capacities, waveform trigger,
 * actual timing and seamless front->post clock handoff. */
#include <assert.h>
#include <stdio.h>
#include "post_run_log.h"
static PostRunLog l;

static void sample(uint32_t t,bool scan,bool dark){
    PostSlowRecord s={.t_us=t,.rgb={{800,750,700},{600,550,500}}};
    PostWaveRecord w={.rgb={{800,750,700},{600,550,500}},.enc_x2=12,.left_offset_us=700,.right_offset_us=1400};
    post_log_sample(&l,s,w,scan,dark);
}

int main(void){
    post_log_start(&l,0);
    post_log_event(&l,PL_FRONT,0,0,0,0,0,0,0);
    for(unsigned i=0;i<100;i++)sample(i*10000,false,true);
    assert(l.slow_count==10&&l.wave_count==0);
    post_log_finish(&l);
    assert(!post_log_resume(&l,800000)); // cannot go backwards
    assert(post_log_resume(&l,1000000));
    post_log_event(&l,PL_X_MEASURE,0,0,0,0,0,0,2);
    post_log_event(&l,PL_GYRO,0,0,0,0,0,0,3);
    for(unsigned i=0;i<100;i++)sample(i*10000,true,i>=30&&i<50);
    assert(l.wave_count==16+20+16);
    assert(l.wave[0].t_us==1140000&&l.wave[51].t_us==1650000);
    for(unsigned i=1;i<l.wave_count;i++)assert(l.wave[i].t_us-l.wave[i-1].t_us==10000);
    assert(l.wave[0].scan_id==1&&l.wave[0].rgb[1][2]==500&&l.wave[0].right_offset_us==1400);
    assert(l.wave_max_gap_us==10000&&l.wave_gap_count==0);
    assert(l.slow_count==20&&post_log_slow_at(&l,10)->t_us==1000000);
    post_log_event(&l,PL_RETRY_ALIGN,1000000,0,0,0,40,1500,3);
    assert(l.events[3].angle_mdeg==1500);
    post_log_event(&l,PL_X_REMEASURE,1000000,0,0,1,0,0,3);
    sample(1000000,true,true);sample(1020000,true,true);
    assert(l.wave[52].scan_id==2&&l.wave_gap_count==1&&l.wave_max_gap_us==20000);
    for(unsigned i=0;i<POST_LOG_WAVE_CAPACITY+10;i++)sample(1030000+i*10000,true,true);
    assert(l.wave_count==POST_LOG_WAVE_CAPACITY&&l.wave_dropped>0);
    uint32_t stored=l.wave_count;
    post_log_finish(&l);sample(99999999,true,true);
    assert(l.wave_count==stored);
    post_log_start(&l,0);
    for(unsigned i=0;i<POST_LOG_SLOW_CAPACITY+10;i++)sample(i*100000,false,false);
    assert(l.slow_count==POST_LOG_SLOW_CAPACITY&&l.slow_total==POST_LOG_SLOW_CAPACITY+10);
    assert(post_log_slow_at(&l,0)->t_us==1000000);
    for(unsigned i=0;i<POST_LOG_EVENT_CAPACITY+1;i++)post_log_event(&l,PL_ACCEPT,i,1,0,0,0,0,0);
    assert(l.event_count==POST_LOG_EVENT_CAPACITY&&l.event_dropped==1);
    post_log_start(&l,0);assert(l.valid&&l.wave_count==0&&l.slow_count==0&&l.event_count==0&&l.wave_dropped==0);
#ifdef POST_LOG_INTEGRATED
    // 100 s front + 136 s post, seven accepted crossings and eight
    // remeasurements. Preserve both phases and all 15 synthetic waveforms.
    post_log_event(&l,PL_FRONT,0,0,0,0,0,0,0);
    for(unsigned i=0;i<10000;i++)sample(i*10000,false,false);
    assert(post_log_resume(&l,100000000));
    for(unsigned i=0;i<13600;i++){
        unsigned phase=i/800, p=i%800;
        if(phase<15&&p==0)post_log_event(&l,PL_X_MEASURE,i*10000,0,0,0,0,0,0);
        sample(i*10000,phase<15,phase<15&&p>=50&&p<160);
    }
    assert(l.slow_count==2360&&l.slow_total==2360);
    assert(l.wave_count==15*(110+32)&&l.wave_dropped==0);
    assert(post_log_slow_at(&l,0)->phase==PL_FRONT&&post_log_slow_at(&l,2359)->t_us==235900000);
#endif
    printf("POST logger unit test OK: RAM=%zu bytes; 10Hz/base, 100Hz/trigger, pre/post, overflow, phase handoff\n",sizeof(l));
}
