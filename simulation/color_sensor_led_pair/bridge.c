/* Host-only: included after the old optical host plant, before main().
 * No changes to the firmware source files themselves. */
#define POST_TRACE_HOST
#include "Post_Line_Trace_LR.c"
static int post_policy; // 0..3 original, 4..6 realism candidates
#include "entry_recovery.h"
#include "inward_trace.h"

static double post_yaw,post_bias;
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
    if(fabs(delta)>RAD(12))return false;
    *direction=yaw+delta;
    fprintf(stderr,"INTEGRATED tangent retained=%d delta_deg=%.4f\n",front_n,DEG(delta));
    return true;
}
static void integrated_stage(const char *name,int nx,int ny,int retry){
    printf("STAGE,%u,%s,%d,%d,%d,%.6f,%.6f,%.9f,%.6f,%.6f,%.6f,%.6f\n",
           clock_us,name,nx,ny,retry,x,y,heading,encoder[4],encoder[0],velocity[4],velocity[0]);
}
static int integrated_sample(double v,double w,Observation *o){
    if(clock_us-control_start>=240000000U){commands[4]=commands[0]=0;return 0;}
    const double dps=360./(PI*WHEEL);
    commands[4]=(int32_t)lround(clip((v-TRACK*w/2)*dps,-320,320));
    commands[0]=(int32_t)lround(clip((v+TRACK*w/2)*dps,-320,320));
    advance(10000U);
    float imu[3];hub_imu_get_angular_velocity(imu);
    double dt=(clock_us-post_last_clock)*1e-6;
    post_yaw+=RAD(imu[2]-post_bias)*dt;post_last_clock=clock_us;
    // The controller sees quantized motor encoders and gyro, never x/y/heading.
    double mm=PI*WHEEL/360.;
    o->t=(clock_us-control_start)*1e-6;o->yaw=post_yaw;
    o->enc=mm*((double)pup_motor_get_count(&motors[4])+pup_motor_get_count(&motors[0]))/2.;
    o->vl=mm*pup_motor_get_speed(&motors[4]);o->vr=mm*pup_motor_get_speed(&motors[0]);
    for(int j=0;j<2;j++){
        pup_color_rgb_t z=pup_color_sensor_rgb(&devices[j?3:2]);
        double r=z.r,g=z.g,b=z.b,hi=fmax(r,fmax(g,b)),lo=fmin(r,fmin(g,b)),delta=hi-lo;
        double val=(r+g+b)*100./3072.;
        o->colored[j]=hi>30.72&&delta/hi>=.20;
        o->red[j]=o->colored[j]&&hi==r&&delta>0&&fabs(60.*(g-b)/delta)<15.;
        o->dark[j]=(post_cal_white[j]-val)/(post_cal_white[j]-post_cal_black[j]);
    }
    return 1;
}
/* Re-estimate the gyro offset while the vehicle is actually stopped.
 * Uses only observed wheel speeds and the gyro; never the truth yaw. */
static bool refresh_bias(Trial *c){
    if(!stop(c))return false;
    double sum=0;int n=0;
    for(int k=0;k<100;k++){
        if(!step(c,0,0))return false;
        if(fmax(fabs(c->o.vl),fabs(c->o.vr))<.35 && k>=30){
            float gyro[3];hub_imu_get_angular_velocity(gyro);
            if(isfinite(gyro[2])){sum+=gyro[2];n++;}
        }
        if(n>=30)break;
    }
    if(n<30)return fail(c,"stationary_bias_unavailable");
    double estimate=sum/n;
    if(fabs(estimate-post_bias)>2.0)return fail(c,"stationary_bias_outlier");
    fprintf(stderr,"INTEGRATED bias previous=%.5f new=%.5f\n",post_bias,estimate);
    post_bias=estimate;stage(c,"gyro_recalibrated",0);
    return true;
}
static bool resume_bonus(Trial *c,int side,double forward){
    memset(c,0,sizeof(*c));
    c->read=integrated_sample;c->stage=integrated_stage;c->side=side;c->forward=forward;c->stall_start=-1;
    c->start_time=(clock_us-control_start)*1e-6;
    // Red candidate was already confirmed to be armed by the main controller.
    // Brake immediately, with no additional commanded travel.
    c->o.t=c->start_time;c->o.yaw=post_yaw;
    c->o.enc=(PI*WHEEL/360.)*((double)pup_motor_get_count(&motors[4])+pup_motor_get_count(&motors[0]))/2.;
    c->o.vl=(PI*WHEEL/360.)*pup_motor_get_speed(&motors[4]);
    c->o.vr=(PI*WHEEL/360.)*pup_motor_get_speed(&motors[0]);
    if(!red_stop(c))return false;
    stage(c,"red1_stopped",0);
    if(post_policy>=1 && !refresh_bias(c))return false;
    c->origin=c->o.yaw;
    if(post_policy>=2){
        double direction;
        if(front_tangent(c->o.yaw,&direction))c->origin=direction;
    }
    if(!turn(c,side*PI,"pivot180")||!(post_policy>=7?inward_trace(c,true):trace(c,true)))return false;
    stage(c,"red2_stopped",0);
    if(post_policy>=4&&!refresh_bias(c))return false;
    if(!turn(c,side*PI/2,"pivot90_grid"))return false;
    if(post_policy>=3){
        if(!first_cross_recover(c))return false;
        for(int i=2;i<=4;i++)if(!(post_policy>=7?later_x_recover(c,i):post_policy>=4?robust_window(c,true,i,false,155.):crossing(c,true,i)))return false;
    }else for(int i=1;i<=4;i++)if(!crossing(c,true,i))return false;
    if(!centre(c,"back_into_goal_column")||!turn(c,side*PI/2,"pivot90_goal"))return false;
    if(post_policy>=3 && entry_inward_mm>0){
        if(!first_y_after_entry_shift(c))return false;
        for(int i=2;i<=3;i++)if(!(post_policy>=4?robust_window(c,false,i,false,155.):crossing(c,false,i)))return false;
    }else for(int i=1;i<=3;i++)if(!(post_policy>=4?robust_window(c,false,i,false,i==1?85.:155.):crossing(c,false,i)))return false;
    if(!centre(c,"back_into_goal")||!stop(c))return false;
    c->r.reason="complete";stage(c,"complete",0);post_music=true;return true;
}
void integrated_red_handoff(int side,float gyro_yaw_deg,float gyro_bias_dps,
                            float bw,float bb,float dw,float db){
    post_policy=(int)read_env_signed("INTEGRATED_POLICY",0,0,9);
    post_yaw=RAD(gyro_yaw_deg);post_bias=gyro_bias_dps;post_last_clock=clock_us;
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
    fflush(stdout);
    exit(ok?0:3);
}
