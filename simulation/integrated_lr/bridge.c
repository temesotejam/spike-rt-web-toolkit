/* Host-only: included after the old optical host plant, before main().
 * No changes to the firmware source files themselves. */
#define POST_TRACE_HOST
#include "Post_Line_Trace_LR.c"

static double post_yaw,post_bias;
static uint32_t post_last_clock;
static double post_cal_white[2],post_cal_black[2];
static bool post_music;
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
        pup_color_rgb_t z=pup_color_sensor_rgb(&devices[j?3:1]);
        double r=z.r,g=z.g,b=z.b,hi=fmax(r,fmax(g,b)),lo=fmin(r,fmin(g,b)),delta=hi-lo;
        double val=(r+g+b)*100./3072.;
        o->colored[j]=hi>30.72&&delta/hi>=.20;
        o->red[j]=o->colored[j]&&hi==r&&delta>0&&fabs(60.*(g-b)/delta)<15.;
        o->dark[j]=(post_cal_white[j]-val)/(post_cal_white[j]-post_cal_black[j]);
    }
    return 1;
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
    c->origin=c->o.yaw; // measured orientation at rest, not the ideal course heading
    stage(c,"red1_stopped",0);
    if(!turn(c,side*PI,"pivot180")||!trace(c,true))return false;
    stage(c,"red2_stopped",0);
    if(!turn(c,side*PI/2,"pivot90_grid"))return false;
    for(int i=1;i<=4;i++)if(!crossing(c,true,i))return false;
    if(!centre(c,"back_into_goal_column")||!turn(c,side*PI/2,"pivot90_goal"))return false;
    for(int i=1;i<=3;i++)if(!crossing(c,false,i))return false;
    if(!centre(c,"back_into_goal")||!stop(c))return false;
    c->r.reason="complete";stage(c,"complete",0);post_music=true;return true;
}
void integrated_red_handoff(int side,float gyro_yaw_deg,float gyro_bias_dps,
                            float bw,float bb,float dw,float db){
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
    fflush(stdout);
    exit(ok?0:3);
}
