/* Host-only adapter with provisional differential-drive plant. */
#include "host_spike.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <math.h>
#include <string.h>
static uint32_t clock_us;
static bool menu_seen, run_mode, returned, control_active;
static bool host_field_mode, host_manual_tone;
static uint32_t control_start;
static unsigned nonzero_commands;
extern void Main(intptr_t);
static pup_motor_t motors[5];
static pup_device_t devices[5];
static int32_t commands[5];
static double velocity[5], encoder[5];
static bool plant_mode, long_mode;
static bool host_select_right;
static int sensor_reflection_b, sensor_reflection_d;
static uint16_t sensor_rgb_b[3], sensor_rgb_d[3];
static bool host_led_correction=false;
static double host_ambient_fraction=0.15;
static uint32_t pair_next_update[2]={0,0};
static pup_color_rgb_t pair_cache[2];
static bool pair_cache_valid[2]={false,false};
static uint32_t host_step_limit_us=2500U;
static uint32_t next_trace, next_imu;
static bool imu_active, imu_dispatch, imu_token;
static unsigned imu_samples;
extern void imu_sampler_task(intptr_t);
static double yaw_dps;
static double x=0,y=12,heading=0;
static unsigned char *course_rgb;
static int course_w,course_h;
/* Provisional optical response sensitivity models (not measured curves).
 * 0: existing integer box footprint, 1: Gaussian + bilinear, 2: Gaussian
 * with broad negative surround to probe edge overshoot sensitivity. */
static int optical_model=0;
static double optical_sigma_mm=3.0, optical_surround=0.25;
/* Reflectance endpoints are actual prior calibration pairs (scale 0..100).
 * Set separately for each sensor; keep the historical pair as defaults.
 * Optical shape and endpoints are independent; RGB chromatic response is
 * a provisional per-channel linear mapping, not measured spectral data. */
static double sensor_b_white=82.4, sensor_b_black=26.4;
static double sensor_d_white=72.1, sensor_d_black=21.1;
static float *optical_rgb;
static void prepare_optical(void);
static double origin_x,origin_y;
/* Provisional host geometry; optionally overridden for controlled A/B runs. */
static double sensor_half_spacing_mm=12.0;
static double host_tau=0.110773, wheel_scale_l=1, wheel_scale_r=1, sensor_forward=35, rgb_gain=1;
static uint32_t host_start_wait_us=200000U, gyro_dropout_start_us=0, gyro_dropout_length_us=0;
static double gyro_bias=0, gyro_run_drift=0;
/* Post-calibration disturbance model. All zero/default values preserve
 * historical replay. Time is relative to simulated force-start release;
 * trial windows are imposed by host only, never exposed to firmware. */
static double track_scale=1, slip_l=0,slip_r=0,slip_start=0,slip_duration=0;
static double light_start=0,light_duration=0,light_ramp=.25;
static double light_gain_delta=0,light_offset=0,light_asym=0,light_tint=0;
static double light_flicker_hz=100.0;
static double light_flicker=0,light_noise=0;
static unsigned light_seed=1U;
static double true_travel=0,encoder_travel=0,true_yaw=0,encoder_yaw=0;
/* Optional reproducible plant-only uncertainty. Fixed time ticks make the
 * physical disturbance independent of firmware sampling/number of reads. */
static double realism=0, motor_tau_asym=0, low_speed_ripple=0, rolling_wander=0;
static double gyro_noise_amp=0,gyro_wander_amp=0,slip_burst_amp=0;
static double sensor_skew_mm=0, cup_yaw_deg=0,cup_x=0,cup_y=0;
static unsigned realism_seed=1,phys_rng=1;
static double drift_l=0,drift_r=0,gyro_wander=0,gyro_noise=0,burst_l=0,burst_r=0;
static uint32_t phys_next=0,burst_until=0,cup_until=0;
static bool cup_triggered=false;
static double cup_rate=0;
static uint32_t sensor_period[2],sensor_delay[2],sensor_next[2];
static bool sensor_valid[2];
static pup_color_rgb_t sensor_cache[2];
typedef struct {uint32_t t;double x,y,h;} PoseHist;
static PoseHist pose_hist[128];static unsigned pose_n=0,pose_cursor=0;
static double phys_rand(void){
    phys_rng=1664525U*phys_rng+1013904223U;
    return 2.0*((phys_rng>>8)/16777215.0)-1.0;
}
static void remember_pose(void){
    pose_hist[pose_cursor]=(PoseHist){clock_us,x,y,heading};
    pose_cursor=(pose_cursor+1)%128;if(pose_n<128)pose_n++;
}
static PoseHist old_pose(uint32_t target){
    PoseHist now={clock_us,x,y,heading};
    for(unsigned i=0;i<pose_n;i++){
        PoseHist p=pose_hist[(pose_cursor+127-i)%128];
        if(p.t<=target){
            if(now.t<=p.t)return p;
            double f=(double)(target-p.t)/(now.t-p.t);
            return (PoseHist){target,p.x+f*(now.x-p.x),p.y+f*(now.y-p.y),p.h+f*(now.h-p.h)};
        }
        now=p;
    }
    return now;
}
static void realism_tick(void){
    if(!realism || clock_us<phys_next)return;
    phys_next=clock_us+10000U;
    /* Low-frequency rolling-resistance / effective-radius variation, bounded
       fast gyro noise plus slower bias wander, and independent short slip. */
    drift_l=.96*drift_l+.04*phys_rand()*rolling_wander;
    drift_r=.96*drift_r+.04*phys_rand()*rolling_wander;
    gyro_wander=gyro_wander_amp*(.65*sin(clock_us*1e-6*.57+realism_seed*.73)+.35*sin(clock_us*1e-6*.131+realism_seed*1.41));
    gyro_noise=gyro_noise_amp*phys_rand();
    if(clock_us>=burst_until){
        burst_l=burst_r=0;
        if(phys_rand()>0.985){
            double amp=slip_burst_amp*(.55+.45*fabs(phys_rand()));
            if(phys_rand()>0)burst_l=amp;else burst_r=amp;
            burst_until=clock_us+100000U+(uint32_t)(fabs(phys_rand())*250000U);
        }
    }
}

static double disturbance_time(void){
    return control_active?fmax(0.0,((double)clock_us-control_start-host_start_wait_us-200000.0)*1e-6):0.0;
}
static double window_strength(double t,double start,double duration,double ramp){
    if(duration<=0||t<start||t>=start+duration)return 0;
    return ramp>0?fmin(1.0,fmin((t-start)/ramp,(start+duration-t)/ramp)):1.0;
}
static double sample_noise(void){
    light_seed=light_seed*1664525U+1013904223U;
    return ((double)(light_seed>>8)/16777215.0)*2.0-1.0;
}
static pup_color_rgb_t apply_light(pup_color_rgb_t v,int port){
    if(light_duration<=0 || !control_active)return v;
    double t=disturbance_time(),q=window_strength(t,light_start,light_duration,light_ramp);
    if(q<=0)return v;
    double asym=(port==1 || port==2)?light_asym:-light_asym;
    double common=light_offset+asym+light_flicker*sin(2*3.141592653589793*light_flicker_hz*t)+light_noise*sample_noise();
    double g=1.0+q*light_gain_delta;
    double r=v.r*g+10.24*q*(common+light_tint);
    double b=v.b*g+10.24*q*(common-light_tint);
    double green=v.g*g+10.24*q*common;
    return (pup_color_rgb_t){(uint16_t)lround(fmax(0,fmin(1023,r))),
        (uint16_t)lround(fmax(0,fmin(1023,green))),(uint16_t)lround(fmax(0,fmin(1023,b)))};
}

/* Ambient-only optical contribution used by the maimai-style OFF sample.
 * Unlike apply_light(), this does not multiply the LED illumination component:
 * external illumination is added to both LED-ON and LED-OFF measurements and
 * should cancel in ON-OFF subtraction when it is stable over the pair. */
static pup_color_rgb_t host_ambient_component(pup_color_rgb_t surface,int port){
    double t=disturbance_time();
    double q=window_strength(t,light_start,light_duration,light_ramp);
    double asym=(port==2)?light_asym:-light_asym;
    double common=q*(light_offset+asym+
        light_flicker*sin(2.0*3.141592653589793*light_flicker_hz*t)+
        light_noise*sample_noise());
    double ambient_gain=1.0+q*light_gain_delta;
    double base=host_ambient_fraction*ambient_gain;
    double r=surface.r*base+10.24*common+10.24*q*light_tint;
    double g=surface.g*base+10.24*common;
    double b=surface.b*base+10.24*common-10.24*q*light_tint;
    return (pup_color_rgb_t){
        (uint16_t)lround(fmax(0,fmin(1023,r))),
        (uint16_t)lround(fmax(0,fmin(1023,g))),
        (uint16_t)lround(fmax(0,fmin(1023,b)))};
}
static double read_env_signed(const char *key,double def,double lo,double hi){
    const char *v=getenv(key);
    if(!v || !*v) return def;
    char *end; double x=strtod(v,&end);
    if(*end || !isfinite(x) || x<lo || x>hi){fprintf(stderr,"Invalid %s\n",key);exit(2);}
    return x;
}
static int sensor_footprint_px=3;
static uint32_t stop_us=60000000;
static double goal_x,goal_y,goal_radius;
static uint32_t goal_press_start;
static bool goal_seen;
static void load_course(const char *path){
    FILE *f=fopen(path,"rb");int maxval;char magic[3];
    if(!f || fscanf(f,"%2s%d%d%d",magic,&course_w,&course_h,&maxval)!=4 ||
       magic[0]!='P'||magic[1]!='6'||course_w!=1058||course_h!=719||maxval!=255){
        fputs("Invalid course PPM\n",stderr);exit(2);
    }
    fgetc(f);
    size_t n=(size_t)course_w*course_h*3;
    course_rgb=malloc(n);
    if(!course_rgb||fread(course_rgb,1,n,f)!=n){fputs("Truncated course PPM\n",stderr);exit(2);}
    fclose(f);
    if(optical_model)prepare_optical();
}
static float *blur_course(double sigma_px){
    const size_t n=(size_t)course_w*course_h*3;
    float *a=malloc(n*sizeof(float)),*b=malloc(n*sizeof(float));
    if(!a||!b)exit(2);
    int rad=(int)ceil(4*sigma_px); double weights[129],total=0;
    if(rad>64)exit(2);
    for(int i=-rad;i<=rad;i++){weights[i+rad]=exp(-0.5*i*i/(sigma_px*sigma_px));total+=weights[i+rad];}
    for(int i=0;i<=2*rad;i++)weights[i]/=total;
    for(int y=0;y<course_h;y++)for(int x=0;x<course_w;x++)for(int c=0;c<3;c++){
        double value=0;
        for(int i=-rad;i<=rad;i++){int xx=x+i;value+=weights[i+rad]*(xx>=0&&xx<course_w?course_rgb[(y*course_w+xx)*3+c]:255);}
        a[(y*course_w+x)*3+c]=value;
    }
    for(int y=0;y<course_h;y++)for(int x=0;x<course_w;x++)for(int c=0;c<3;c++){
        double value=0;
        for(int i=-rad;i<=rad;i++){int yy=y+i;value+=weights[i+rad]*(yy>=0&&yy<course_h?a[(yy*course_w+x)*3+c]:255);}
        b[(y*course_w+x)*3+c]=value;
    }
    free(a);return b;
}
static void prepare_optical(void){
    optical_rgb=blur_course(optical_sigma_mm/4.0);
    if(optical_model==2){
        float *wide=blur_course(optical_sigma_mm*2.4/4.0);
        size_t n=(size_t)course_w*course_h*3;
        for(size_t i=0;i<n;i++)optical_rgb[i]=(1.0+optical_surround)*optical_rgb[i]-optical_surround*wide[i];
        free(wide);
    }
}
static double optical_sample(double px,double py,int c){
    int x0=(int)floor(px),y0=(int)floor(py);double dx=px-x0,dy=py-y0,value=0;
    for(int j=0;j<=1;j++)for(int i=0;i<=1;i++){
        int x=x0+i,y=y0+j;
        double v=x>=0&&x<course_w&&y>=0&&y<course_h?optical_rgb[(y*course_w+x)*3+c]:255;
        value+=(i?dx:1-dx)*(j?dy:1-dy)*v;
    }
    return value;
}
static pup_color_rgb_t raster_sensor(double sx,double sy,int port){
    if(optical_model){
        double px=origin_x+sx/4,py=origin_y-sy/4;
        double black=(port==1 || port==2)?sensor_b_black:sensor_d_black,white=(port==1 || port==2)?sensor_b_white:sensor_d_white;
        uint16_t rgb[3];
        for(int c=0;c<3;c++){
            double sample=optical_sample(px,py,c)/255.0;
            double value=(black+(white-black)*sample)*10.24*rgb_gain;
            rgb[c]=(uint16_t)lround(fmax(0.0,fmin(1023.0,value)));
        }
        return (pup_color_rgb_t){rgb[0],rgb[1],rgb[2]};
    }
    int px=(int)lround(origin_x+sx/4),py=(int)lround(origin_y-sy/4);
    double sum[3]={0,0,0};
    int radius=sensor_footprint_px/2;
    int sample_count=sensor_footprint_px*sensor_footprint_px;
    for(int dy=-radius;dy<=radius;dy++)for(int dx=-radius;dx<=radius;dx++){
        int a=px+dx,b=py+dy;
        for(int c=0;c<3;c++)sum[c]+=(a>=0&&a<course_w&&b>=0&&b<course_h)?course_rgb[3*(b*course_w+a)+c]:255;
    }
    double black=port==1?sensor_b_black:sensor_d_black,white=port==1?sensor_b_white:sensor_d_white;
    uint16_t rgb[3];
    double max_sum=255.0*sample_count;
    for(int c=0;c<3;c++)rgb[c]=(uint16_t)lround((black+(white-black)*sum[c]/max_sum)*10.24*rgb_gain);
    return (pup_color_rgb_t){rgb[0],rgb[1],rgb[2]};
}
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
    while(us){uint32_t step=us>host_step_limit_us?host_step_limit_us:us;double dt=step*1e-6;
        realism_tick();
        for(int p=0;p<5;p++){
            double old=velocity[p],cmd=commands[p],tau=host_tau;
            if(realism && (p==4||p==0)){
                double sign=p==4?1.:-1.;
                tau*=1.+sign*motor_tau_asym;
                /* Motor feedback sees actual shaft motion. Modest speed
                   tracking ripple is larger near low-speed commands. */
                double low=fmax(0.,1.-fabs(cmd)/130.);
                cmd*=1.+low*low_speed_ripple*sin(2.*3.141592653589793*(p==4?1.7:2.1)*clock_us*1e-6+realism_seed*sign);
            }
            velocity[p]+=(cmd-old)*(1-exp(-dt/tau));encoder[p]+=(old+velocity[p])*0.5*dt;
        }
        if(plant_mode){
            double el=velocity[4]*3.141592653589793*88/360,er=velocity[0]*3.141592653589793*88/360;
            double slip=window_strength(disturbance_time(),slip_start,slip_duration,.05);
            double l=el*wheel_scale_l*(1.0-slip*slip_l),r=er*wheel_scale_r*(1.0-slip*slip_r);
            if(realism){l*=1.+drift_l-burst_l;r*=1.+drift_r-burst_r;}
            double w=(r-l)/(144*track_scale),v=(r+l)/2;
            /* A hypothetical finite-duration angular disturbance from cup
               contact. Not a cup collision/force model; trigger by physical
               proximity of the front body, not a controller stage. */
            if(realism && cup_yaw_deg!=0 && !cup_triggered && v>20){
                double fx=x+(sensor_forward+15)*cos(heading),fy=y+(sensor_forward+15)*sin(heading);
                if(hypot(origin_x+fx/4-cup_x,origin_y-fy/4-cup_y)<9.0){
                    cup_triggered=true;cup_until=clock_us+250000U;
                    cup_rate=cup_yaw_deg*3.141592653589793/180/.25;
                    fprintf(stderr,"HOST CUP_PROXY start_us=%u yaw_deg=%.2f\n",clock_us,cup_yaw_deg);
                }
            }
            if(cup_triggered && clock_us<cup_until)w+=cup_rate;
            if(control_active){
                true_travel+=v*dt;encoder_travel+=(el+er)*.5*dt;
                true_yaw+=w*dt*180/3.141592653589793;
                encoder_yaw+=(er-el)/144*dt*180/3.141592653589793;
            }
            yaw_dps=w*180/3.141592653589793;
            x+=v*cos(heading+w*dt/2)*dt;y+=v*sin(heading+w*dt/2)*dt;heading+=w*dt;
        }
        clock_us+=step;us-=step;if(realism)remember_pose();
        while(imu_active && clock_us>=next_imu){
            const uint32_t since_start=clock_us-control_start;
            const bool dropout=control_active && gyro_dropout_length_us>0U &&
                since_start>=gyro_dropout_start_us &&
                since_start-gyro_dropout_start_us<gyro_dropout_length_us;
            if(!dropout){imu_dispatch=true;imu_token=true;imu_sampler_task(0);imu_dispatch=false;imu_samples++;}
            next_imu+=2500;
        }
        if(long_mode && control_active && clock_us>=next_trace){printf("TRACE,%u,%.3f,%.3f,%.6f,%.3f,%.3f,%d,%d,%u,%u,%u,%u,%u,%u\n",clock_us,x,y,heading,velocity[4],velocity[0],sensor_reflection_b,sensor_reflection_d,sensor_rgb_b[0],sensor_rgb_b[1],sensor_rgb_b[2],sensor_rgb_d[0],sensor_rgb_d[1],sensor_rgb_d[2]);next_trace=clock_us+100000;}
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
void ext_tsk(void){if(!menu_seen || (run_mode && (!returned || !nonzero_commands))){fputs("HOST premature task exit\n",stderr);exit(1);} if(course_rgb)printf("HOST CHECKPOINT %d\n",goal_seen?1:0); if(plant_mode)printf("HOST PLANT x=%.3f y=%.3f heading=%.6f\n",x,y,heading);printf("HOST IMU SAMPLES %u\n",imu_samples);printf("HOST ODOM true_mm=%.3f encoder_mm=%.3f true_yaw=%.3f encoder_yaw=%.3f\n",true_travel,encoder_travel,true_yaw,encoder_yaw);puts("HOST MAIN MENU EXIT OK");exit(0);}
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
static pup_color_rgb_t host_surface_sample(int port,int idx){
    double half_spacing=course_rgb?sensor_half_spacing_mm:20.0;
    double lat=idx==0?half_spacing:-half_spacing;
    PoseHist p={clock_us,x,y,heading};
    if(realism && sensor_delay[idx])p=old_pose(clock_us>sensor_delay[idx]?clock_us-sensor_delay[idx]:0);
    double fw=sensor_forward+(realism?(idx==0?sensor_skew_mm:-sensor_skew_mm):0.);
    double sx=p.x+fw*cos(p.h)-lat*sin(p.h),sy=p.y+fw*sin(p.h)+lat*cos(p.h);
    pup_color_rgb_t value;
    if(course_rgb)value=raster_sensor(sx,sy,port);
    else {
        double dist=line_distance(sx,sy);
        double norm=fmax(0,fmin(1,(dist-12)/10));
        double black=idx==0?sensor_b_black:sensor_d_black,white=idx==0?sensor_b_white:sensor_d_white;
        uint16_t rgb=(uint16_t)lround((black+(white-black)*norm)*1024/100);
        value=(pup_color_rgb_t){rgb,rgb,rgb};
    }
    return value;
}
pup_color_rgb_t pup_color_sensor_rgb(pup_device_t *d){
    if(!plant_mode)return (pup_color_rgb_t){100,100,100};
    /* Adopted wiring: C=left color sensor, D=right color sensor, B=Force. */
    int idx=d->port==2?0:1;
    if(d->port!=2 && d->port!=3)return (pup_color_rgb_t){0,0,0};
    if(host_led_correction && control_active){
        if(!pair_cache_valid[idx] || clock_us>=pair_next_update[idx]){
            /* ON sample at t: LED-reflected surface + ambient. */
            uint32_t saved_clock=clock_us;
            pup_color_rgb_t surface_on=host_surface_sample(d->port,idx);
            pup_color_rgb_t ambient_on=host_ambient_component(surface_on,d->port);
            pup_color_rgb_t on={
                (uint16_t)fmax(0,fmin(1023,(int)surface_on.r+(int)ambient_on.r)),
                (uint16_t)fmax(0,fmin(1023,(int)surface_on.g+(int)ambient_on.g)),
                (uint16_t)fmax(0,fmin(1023,(int)surface_on.b+(int)ambient_on.b))};
            /* OFF sample is 10ms later: advance plant pose as well as light
             * phase so the robot/sensor can move across a line edge between
             * the two measurements. */
            clock_us=saved_clock+10000U;
            pup_color_rgb_t surface_off=host_surface_sample(d->port,idx);
            pup_color_rgb_t off=host_ambient_component(surface_off,d->port);
            clock_us=saved_clock;
            /* ON = LED-reflected signal + ambient; OFF = ambient only.
             * Subtraction therefore isolates the LED-reflected signal.
             * Residual error represents ambient change during the 10 ms pair. */
            pair_cache[idx]=(pup_color_rgb_t){
                (uint16_t)fmax(0,fmin(1023,(int)on.r-(int)off.r)),
                (uint16_t)fmax(0,fmin(1023,(int)on.g-(int)off.g)),
                (uint16_t)fmax(0,fmin(1023,(int)on.b-(int)off.b))};
            pair_cache_valid[idx]=true;
            pair_next_update[idx]=clock_us+20000U; /* fixed 50 Hz correction */
        }
        return pair_cache[idx];
    }
    if(realism && sensor_valid[idx] && clock_us<sensor_next[idx])return sensor_cache[idx];
    pup_color_rgb_t value=apply_light(host_surface_sample(d->port,idx),d->port);
    if(realism){sensor_valid[idx]=true;sensor_next[idx]=clock_us+sensor_period[idx];sensor_cache[idx]=value;}
    int reflection=((int)value.r+(int)value.g+(int)value.b)*100/3072;
    if(d->port==2){sensor_reflection_b=reflection;sensor_rgb_b[0]=value.r;sensor_rgb_b[1]=value.g;sensor_rgb_b[2]=value.b;}
    if(d->port==3){sensor_reflection_d=reflection;sensor_rgb_d[0]=value.r;sensor_rgb_d[1]=value.g;sensor_rgb_d[2]=value.b;}
    return value;
}
bool pup_force_sensor_touched(pup_device_t *d){(void)d;if(!run_mode)return menu_seen;if(returned)return true;if(!control_active)return false;uint32_t t=clock_us-control_start;if(goal_radius>0 && t>host_start_wait_us+200000U && !goal_seen && hypot(x-goal_x,y-goal_y)<=goal_radius){goal_seen=true;goal_press_start=t;}
    return (t>=host_start_wait_us && t-host_start_wait_us<200000U)||(!host_field_mode && goal_seen && t>=goal_press_start && t-goal_press_start<200000)||(long_mode?(t>=stop_us && t-stop_us<200000):(t>=1200000 && t<1400000));}
pbio_error_t hub_button_is_pressed(hub_button_t *b){*b=0;if(!run_mode || returned || control_active)return PBIO_SUCCESS;if(host_select_right){if((clock_us>=3100000 && clock_us<3200000)||(clock_us>=3300000 && clock_us<3400000))*b=HUB_BUTTON_LEFT;else if(clock_us>=3500000 && clock_us<3700000)*b=HUB_BUTTON_CENTER;}else if(clock_us>=3100000 && clock_us<3300000)*b=HUB_BUTTON_CENTER;return PBIO_SUCCESS;}
uint16_t hub_battery_get_voltage(void){return 8000;}
void hub_display_char(char c){if(c=='L')menu_seen=true;if(c=='M')returned=true;}
void hub_display_number(int8_t n){(void)n;}
void hub_light_off(void){}
void hub_light_on_color(int c){(void)c;}
void hub_speaker_play_tone(int f,int ms){
    if(ms==SOUND_MANUAL_STOP){host_manual_tone=true;fprintf(stderr,"HOST TONE start_us=%u freq=%d\n",clock_us,f);}
}
void hub_speaker_stop(void){
    if(host_manual_tone){fprintf(stderr,"HOST TONE stop_us=%u\n",clock_us);host_manual_tone=false;}
}
void hub_speaker_set_volume(int v){(void)v;}
pbio_error_t hub_imu_init(void){return PBIO_SUCCESS;}
void hub_imu_get_acceleration(float *a){a[0]=a[1]=0;a[2]=9800;}
void hub_imu_get_angular_velocity(float *a){a[0]=a[1]=0;a[2]=(float)(yaw_dps+gyro_bias+(realism?gyro_wander+gyro_noise:0)+(control_active && clock_us-control_start>host_start_wait_us+200000U ? gyro_run_drift : 0.0));}
int main(int argc,char **argv){(void)argv;
    optical_model=(int)read_env_signed("HOST_OPTICAL_MODEL",0,0,2);
    optical_sigma_mm=read_env_signed("HOST_OPTICAL_SIGMA_MM",3.0,1.0,10.0);
    optical_surround=read_env_signed("HOST_OPTICAL_SURROUND",0.25,0.0,0.7);
    sensor_b_white=read_env_signed("HOST_SENSOR_B_WHITE",sensor_b_white,0,100);
    sensor_b_black=read_env_signed("HOST_SENSOR_B_BLACK",sensor_b_black,0,100);
    sensor_d_white=read_env_signed("HOST_SENSOR_D_WHITE",sensor_d_white,0,100);
    sensor_d_black=read_env_signed("HOST_SENSOR_D_BLACK",sensor_d_black,0,100);
    if(sensor_b_white<=sensor_b_black || sensor_d_white<=sensor_d_black){
        fputs("Invalid sensor calibration endpoints\n",stderr);return 2;
    }
    host_tau=read_env_signed("HOST_MOTOR_TAU",host_tau,0.005,1);
    realism=read_env_signed("HOST_REALISM",0,0,1);
    realism_seed=(unsigned)read_env_signed("HOST_REALISM_SEED",1,1,2147483647);phys_rng=realism_seed;
    motor_tau_asym=read_env_signed("HOST_MOTOR_TAU_ASYM",0,-.45,.45);
    low_speed_ripple=read_env_signed("HOST_LOW_SPEED_RIPPLE",0,0,.3);
    rolling_wander=read_env_signed("HOST_ROLLING_WANDER",0,0,.1);
    slip_burst_amp=read_env_signed("HOST_SLIP_BURST",0,0,.25);
    gyro_noise_amp=read_env_signed("HOST_GYRO_NOISE_DPS",0,0,5);
    gyro_wander_amp=read_env_signed("HOST_GYRO_WANDER_DPS",0,0,2);
    sensor_skew_mm=read_env_signed("HOST_SENSOR_SKEW_MM",0,-2,2);
    sensor_period[0]=(uint32_t)(1000*read_env_signed("HOST_SENSOR_PERIOD_B_MS",0,0,40));
    sensor_period[1]=(uint32_t)(1000*read_env_signed("HOST_SENSOR_PERIOD_D_MS",0,0,40));
    sensor_delay[0]=(uint32_t)(1000*read_env_signed("HOST_SENSOR_DELAY_B_MS",0,0,40));
    sensor_delay[1]=(uint32_t)(1000*read_env_signed("HOST_SENSOR_DELAY_D_MS",0,0,40));
    cup_yaw_deg=read_env_signed("HOST_CUP_YAW_DEG",0,-12,12);
    cup_x=read_env_signed("HOST_CUP_X",0,0,2000);cup_y=read_env_signed("HOST_CUP_Y",0,0,2000);

    wheel_scale_l=read_env_signed("HOST_WHEEL_SCALE_L",wheel_scale_l,0.5,1.5);
    wheel_scale_r=read_env_signed("HOST_WHEEL_SCALE_R",wheel_scale_r,0.5,1.5);
    sensor_forward=read_env_signed("HOST_SENSOR_FORWARD_MM",sensor_forward,1,100);
    rgb_gain=read_env_signed("HOST_RGB_GAIN",rgb_gain,0.1,1.2);
    track_scale=read_env_signed("HOST_TRACK_SCALE",1,.8,1.2);
    slip_l=read_env_signed("HOST_SLIP_L",0,0,.8);
    slip_r=read_env_signed("HOST_SLIP_R",0,0,.8);
    slip_start=read_env_signed("HOST_SLIP_START_S",0,0,300);
    slip_duration=read_env_signed("HOST_SLIP_DURATION_S",0,0,20);
    light_start=read_env_signed("HOST_LIGHT_START_S",0,0,300);
    light_duration=read_env_signed("HOST_LIGHT_DURATION_S",0,0,300);
    light_ramp=read_env_signed("HOST_LIGHT_RAMP_S",.25,0,30);
    light_gain_delta=read_env_signed("HOST_LIGHT_GAIN_DELTA",0,-.6,.6);
    light_offset=read_env_signed("HOST_LIGHT_OFFSET",0,-30,30);
    light_asym=read_env_signed("HOST_LIGHT_ASYM",0,-20,20);
    light_tint=read_env_signed("HOST_LIGHT_TINT",0,-25,25);
    light_flicker=read_env_signed("HOST_LIGHT_FLICKER",0,0,15);
    light_noise=read_env_signed("HOST_LIGHT_NOISE",0,0,15);
    light_seed=(unsigned)read_env_signed("HOST_LIGHT_SEED",1,1,2147483647);
    light_flicker_hz=read_env_signed("HOST_LIGHT_FLICKER_HZ",100.0,1.0,1000.0);
    host_led_correction=read_env_signed("HOST_LED_CORRECTION",0,0,1)>0.5;
    host_ambient_fraction=read_env_signed("HOST_AMBIENT_FRACTION",0.15,0,1);
    host_start_wait_us=(uint32_t)read_env_signed("HOST_START_WAIT_US",host_start_wait_us,200000,5000000);
    gyro_bias=read_env_signed("HOST_GYRO_BIAS_DPS",0,-5,5);
    gyro_run_drift=read_env_signed("HOST_GYRO_DRIFT_DPS",0,-5,5);
    gyro_dropout_start_us=(uint32_t)(1000000*read_env_signed("HOST_GYRO_DROPOUT_START_S",0,0,300));
    gyro_dropout_length_us=(uint32_t)(1000000*read_env_signed("HOST_GYRO_DROPOUT_LENGTH_S",0,0,10));
    const char *fast_env=getenv("HOST_FAST_SIM");
    if(fast_env && fast_env[0]=='1')host_step_limit_us=10000U;
    const char *boundary_env=getenv("HOST_BOUNDARY_MODE");
    host_select_right=boundary_env && boundary_env[0]=='R';
    const char *field_env=getenv("HOST_FIELD_MODE");
    host_field_mode=field_env && field_env[0]=='1';
    const char *spacing_env=getenv("HOST_SENSOR_CENTER_SPACING_MM");
    if(spacing_env && *spacing_env){double spacing=strtod(spacing_env,NULL);if(!isfinite(spacing)||spacing<=0){fputs("Invalid HOST_SENSOR_CENTER_SPACING_MM\\n",stderr);return 2;}sensor_half_spacing_mm=spacing/2.0;}
    const char *footprint_env=getenv("HOST_SENSOR_FOOTPRINT_PX");
    if(footprint_env && *footprint_env){int footprint=(int)strtol(footprint_env,NULL,10);if(footprint<1||footprint>9||footprint%2==0){fputs("Invalid HOST_SENSOR_FOOTPRINT_PX\\n",stderr);return 2;}sensor_footprint_px=footprint;}
    /* Diagnostic: run the identical raster sampler over a straight, vertical,
     * 20 mm synthetic line centered at column 529 (5 pixels at 4 mm/px). */
    if(argc==3 && strcmp(argv[1],"--sensor-sweep")==0){
        load_course(argv[2]);origin_x=529;origin_y=359;
        puts("offset_mm,b_r,b_g,b_b,b_reflectance,d_r,d_g,d_b,d_reflectance");
        for(int j=-70;j<=70;j++){
            double mm=j*0.5;
            pup_color_rgb_t b=raster_sensor(mm,0,1),d=raster_sensor(mm,0,3);
            printf("%.1f,%u,%u,%u,%.6f,%u,%u,%u,%.6f\n",mm,b.r,b.g,b.b,
                100.0*(b.r+b.g+b.b)/3072.0,d.r,d.g,d.b,100.0*(d.r+d.g+d.b)/3072.0);
        }
        free(optical_rgb);free(course_rgb);return 0;
    }
    run_mode=argc>1;plant_mode=argc>2;long_mode=argc>3;if(argc>4){load_course(argv[4]);origin_x=570;origin_y=35;x=sensor_half_spacing_mm;y=0;heading=-3.141592653589793/2;
    if(argc==12){origin_x=strtod(argv[5],NULL);origin_y=strtod(argv[6],NULL);heading=-strtod(argv[7],NULL)*3.141592653589793/180;x=-sensor_half_spacing_mm*sin(heading);y=sensor_half_spacing_mm*cos(heading);goal_x=(strtod(argv[8],NULL)-origin_x)*4;goal_y=(origin_y-strtod(argv[9],NULL))*4;goal_radius=strtod(argv[10],NULL)*4;stop_us=(uint32_t)(strtod(argv[11],NULL)*1000000);}
    else if(argc!=5){fputs("Invalid scenario arguments\n",stderr);return 2;}}Main(0);fputs("HOST Main returned unexpectedly\n",stderr);return 1;}
