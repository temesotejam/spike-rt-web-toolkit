/* Host-only: included after the old optical host plant, before main().
 * No changes to the firmware source files themselves. */
#define POST_TRACE_HOST
#include "Post_Line_Trace_LR.c"


static double post_yaw,post_bias;
#ifdef SIM_GRID_FUSION
static double post_last_rate;static bool post_rate_started;
#endif
static uint32_t post_last_clock;
static double post_cal_white[2],post_cal_black[2];
static bool post_music;

typedef struct {double d,x,y,yaw;} FrontPoint;
static FrontPoint front_history[500];static int front_n;
static double front_x,front_y,front_dist,front_yaw;
static bool front_started;
/* Only measured short-window encoder/gyro/optical history. The truth pose
 * inside the host is never consulted for the tangent, even in the simulator. */
void integrated_front_observe(int side,float distance,float gyro_yaw_deg,
                              float l,float r,int achromatic){
    const double ya=RAD(gyro_yaw_deg),ds=distance-front_dist;
    if(!front_started || ds<-.1 || ds>30){
        front_x=front_y=0;front_n=0;front_started=true;
    }else{
        double mid=front_yaw+.5*remainder(ya-front_yaw,2*PI);
        front_x+=ds*cos(mid);front_y+=ds*sin(mid);
    }
    front_dist=distance;front_yaw=ya;
    if(!achromatic)return;
    double d=side==1?(l-r)/100.:(r-l)/100.;
    if(d<.10 || d>1.10)return;
    double f=read_env_signed("INTEGRATED_CONTROLLER_FORWARD_MM",55,35,65);
    double lateral=-side*(SPACING/2-inverse_outer(clip(d,.015,.98)));
    FrontPoint a={distance,front_x+f*cos(ya)-lateral*sin(ya),
                  front_y+f*sin(ya)+lateral*cos(ya),ya};
    if(front_n==500){memmove(front_history,front_history+1,499*sizeof(FrontPoint));front_n--;}
    front_history[front_n++]=a;
}
static bool front_tangent(double yaw,double *direction){
    if(front_n<20)return false;
    double end=front_history[front_n-1].d,ax=0,ay=0,bx=0,by=0;int na=0,nb=0;
    for(int k=0;k<front_n;k++){
        FrontPoint p=front_history[k];double d=end-p.d;
        if(d>400&&d<700){ax+=p.x;ay+=p.y;na++;}
        if(d>=0&&d<85){bx+=p.x;by+=p.y;nb++;}
    }
    if(na<6||nb<6)return false;
    double dx=bx/nb-ax/na,dy=by/nb-ay/na;
    if(hypot(dx,dy)<300)return false;
    double delta=remainder(atan2(dy,dx)-yaw,2*PI);
    if(fabs(delta)>RAD(12)){
#ifdef SIM_STABLE_TANGENT
        /* A wider fallback is allowed only for consistent, well-supported
         * measured optical/odometry samples on the final straight. */
        if(fabs(delta)>RAD(18)||na<10||nb<10)return false;
        double norm=hypot(dx,dy),sq=0;int n=0;
        for(int k=0;k<front_n;k++){
            FrontPoint p=front_history[k];double d=end-p.d;
            if((d>400&&d<700)||(d>=0&&d<85)){
                double e=((p.x-ax/na)*dy-(p.y-ay/na)*dx)/norm;
                sq+=e*e;n++;
            }
        }
        double rms=sqrt(sq/fmax(1,n));
        fprintf(stderr,"CAND_TANGENT delta=%.3f rms=%.3f n=%d\n",DEG(delta),rms,n);
        if(rms>15.)return false;
#else
        return false;
#endif
    }
    *direction=yaw+delta;
    fprintf(stderr,"INTEGRATED tangent retained=%d delta_deg=%.4f\n",front_n,DEG(delta));
    return true;
}
static void integrated_stage(const char *name,int nx,int ny,int retry){
    if(!strcmp(name,"retry_align")||!strcmp(name,"cross_accepted"))
        fprintf(stderr,"GRIDPEAK time=%.3f stage=%s %d/%d retry=%d angle=%.4f dt=%.2f truthYaw=%.4f\n",(clock_us-control_start)*1e-6,name,nx,ny,retry,trial.r.correction,trial.r.delta_ms,DEG(heading));
    printf("STAGE,%u,%s,%d,%d,%d,%.6f,%.6f,%.9f,%.6f,%.6f,%.6f,%.6f\n",
           clock_us,name,nx,ny,retry,x,y,heading,encoder[4],encoder[0],velocity[4],velocity[0]);
}
static int integrated_sample(double v,double w,Observation *o){
    if(clock_us-control_start>=240000000U){commands[4]=commands[0]=0;return 0;}
    const double dps=360./(PI*WHEEL);
    if(v==0&&w==0){pup_motor_brake(&motors[4]);pup_motor_brake(&motors[0]);}
    else{
        pup_motor_set_speed(&motors[4],(int32_t)lround(clip((v-TRACK*w/2)*dps,-320,320)));
        pup_motor_set_speed(&motors[0],(int32_t)lround(clip((v+TRACK*w/2)*dps,-320,320)));
    }
    if(sim_sensor_read_us||sim_control_jitter_us){
        uint32_t cycle=10000U+(uint32_t)(sim_control_jitter_us*(.5+.5*sin(clock_us*1e-6*7.13)));
        uint32_t elapsed=clock_us-post_last_clock;
        if(elapsed<cycle)advance(cycle-elapsed);
    }else advance(10000U);
    float imu[3];hub_imu_get_angular_velocity(imu);
    double dt=(clock_us-post_last_clock)*1e-6;
#ifndef SIM_GRID_FUSION
    post_yaw+=RAD(imu[2]-post_bias)*dt;
#endif
    post_last_clock=clock_us;
    // The controller sees quantized motor encoders and gyro, never x/y/heading.
    double mm=PI*WHEEL/360.;
    o->t=(clock_us-control_start)*1e-6;o->yaw=post_yaw;
    o->enc=mm*((double)pup_motor_get_count(&motors[4])+pup_motor_get_count(&motors[0]))/2.;
    o->vl=mm*pup_motor_get_speed(&motors[4]);o->vr=mm*pup_motor_get_speed(&motors[0]);
#ifdef SIM_GRID_FUSION
    // Local measured shaft-rate/gyro fusion, with disagreement fallback.
    // Never assume encoder yaw is true yaw when wheels are slipping.
    double gy=imu[2]-post_bias,en=DEG((o->vr-o->vl)/TRACK),rate=gy;
    if(fabs(gy-en)<8.)rate=(1.-SIM_GRID_FUSION)*gy+SIM_GRID_FUSION*en;
    if(fmax(fabs(o->vl),fabs(o->vr))<.35 && fabs(gy)<5.)rate=0.;
    post_yaw+=RAD(post_rate_started?.5*(post_last_rate+rate):rate)*dt;
    post_rate_started=true;post_last_rate=rate;o->yaw=post_yaw;
#endif
    for(int j=0;j<2;j++){
#ifdef SIM_GRID_TIMED
        uint32_t read_started=clock_us;
#endif
        pup_color_rgb_t z=pup_color_sensor_rgb(&devices[j?3:1]);
#ifdef SIM_GRID_TIMED
        // Clock at API call midpoint, NOT the concealed sensor capture time.
        o->sample_t[j]=(read_started-control_start+.5*(clock_us-read_started))*1e-6;
#endif
        if(z.r>1024||z.g>1024||z.b>1024){commands[4]=commands[0]=0;return 0;}
        double r=z.r,g=z.g,b=z.b,hi=fmax(r,fmax(g,b)),lo=fmin(r,fmin(g,b)),delta=hi-lo;
        double val=(r+g+b)*100./3072.;
        o->colored[j]=hi>30.72&&delta/hi>=.20;
#ifdef SIM_GRID_CHROMA
        // Small absolute channel offsets should not turn a dark black
        // stripe into a high-confidence colored intersection. Preserve the
        // relative gate, and require measured RGB chroma above a floor.
        double span=(post_cal_white[j]-post_cal_black[j])*10.24;
        o->colored[j]=o->colored[j]&&delta>=fmax(SIM_GRID_CHROMA,.045*span);
#endif
        o->red[j]=o->colored[j]&&hi==r&&delta>0&&fabs(60.*(g-b)/delta)<15.;
        o->dark[j]=(post_cal_white[j]-val)/(post_cal_white[j]-post_cal_black[j]);
    }
    if(sim_extra_cycle_us)advance(sim_extra_cycle_us);
    return 1;
}
static double host_gyro_rate(void){
    float a[3];hub_imu_get_angular_velocity(a);return a[2];
}
static bool resume_bonus(Trial *c,int side,double forward){
    memset(c,0,sizeof(*c));
    c->read=integrated_sample;c->stage=integrated_stage;c->side=side;c->forward=forward;c->stall_start=-1;
    c->start_time=(clock_us-control_start)*1e-6;
    c->gyro_rate=host_gyro_rate;c->gyro_bias=&post_bias;
    // Red candidate was already confirmed to be armed by the main controller.
    // Brake immediately, with no additional commanded travel.
    c->o.t=c->start_time;c->o.yaw=post_yaw;
    c->o.enc=(PI*WHEEL/360.)*((double)pup_motor_get_count(&motors[4])+pup_motor_get_count(&motors[0]))/2.;
    c->o.vl=(PI*WHEEL/360.)*pup_motor_get_speed(&motors[4]);
    c->o.vr=(PI*WHEEL/360.)*pup_motor_get_speed(&motors[0]);
    if(!red_stop(c))return false;
    stage(c,"red1_stopped",0);
    if(!refresh_bias(c))return false;
    c->origin=c->o.yaw;
    double direction;
    if(!sim_no_tangent&&front_tangent(c->o.yaw,&direction))c->origin=direction;
    bool ok=post_trace_after_red(c);
    post_music=ok;
    return ok;
}
void integrated_red_handoff(int side,float gyro_yaw_deg,float gyro_bias_dps,
                            float bw,float bb,float dw,float db){
    if((int)read_env_signed("INTEGRATED_POLICY",9,0,9)!=9)abort();
    post_yaw=RAD(gyro_yaw_deg);post_bias=gyro_bias_dps;post_last_clock=clock_us;
#ifdef SIM_GRID_FUSION
    post_rate_started=false;post_last_rate=0;
#endif
    post_cal_white[0]=bw;post_cal_black[0]=bb;post_cal_white[1]=dw;post_cal_black[1]=db;
    double controller_forward=read_env_signed("INTEGRATED_CONTROLLER_FORWARD_MM",55,35,65);
    integrated_stage("red1_detected",0,0,0);
    bool ok=resume_bonus(&trial,side,controller_forward);
    commands[4]=commands[0]=0;
    // Output last sample as well as all prior 10 Hz TRACE records.
    integrated_stage(ok?"music":"failed",trial.r.x,trial.r.y,trial.r.retries);
    printf("RESULT,%s,%d,%d,%d,%d,%.6f,%.6f,%.9f,%.6f,%.6f,%.6f\n",
           trial.r.reason?trial.r.reason:"aborted",trial.r.x,trial.r.y,trial.r.retries,
           post_music,x,y,heading,velocity[4],velocity[0],(clock_us-control_start)*1e-6);
    printf("ODOM,%.6f,%.6f,%.6f,%.6f\n",true_travel,encoder_travel,true_yaw,encoder_yaw);
    sim_report_cups();report_event_sensor();
    fflush(stdout);
    exit(ok?0:3);
}
