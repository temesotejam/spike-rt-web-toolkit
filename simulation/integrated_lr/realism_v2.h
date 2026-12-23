/* Optional simulation-only uncertainty model. No measurement or controller
 * parameter is changed. Distances in mm, angles in rad. The paper cup is
 * a movable disk proxy, not a friction/contact-force or tipping solver. */
#ifndef SIM_REALISM_V2_H
#define SIM_REALISM_V2_H
typedef struct {
    double x,y,x0,y0,radius,travel,min_clearance;
    unsigned contact_steps,episodes;
    bool in_contact;
} SimCup;
static SimCup sim_cups[2];
static bool sim_cups_enabled;
static bool sim_independent_sensor_clock,sim_spatial_light;
static double sim_speed_scale=1,sim_deadband_dps,sim_brake_tau;
static bool sim_braking[5];
static uint32_t sim_sensor_read_us,sim_control_jitter_us,sim_trace_interval_us=100000;
static uint32_t sim_next_control,sim_battery_mv=8000;
static double sim_sigma_b,sim_sigma_d,sim_cup_reaction,sim_cup_shadow,sim_front_extra_mm;
static bool sim_no_tangent;
static double sim_clip(double v,double lo,double hi){return fmax(lo,fmin(hi,v));}
static void sim_config(void){
    sim_independent_sensor_clock=read_env_signed("HOST_INDEPENDENT_SENSOR_CLOCK",0,0,1)!=0;
    sim_spatial_light=read_env_signed("HOST_SPATIAL_LIGHT",0,0,1)!=0;
    sim_speed_scale=read_env_signed("HOST_SPEED_RESPONSE_SCALE",1,.5,1.5);
    sim_deadband_dps=read_env_signed("HOST_MOTOR_DEADBAND_DPS",0,0,50);
    sim_brake_tau=read_env_signed("HOST_BRAKE_TAU",0,0,1);
    sim_sensor_read_us=(uint32_t)read_env_signed("HOST_RGB_READ_US",0,0,50000);
    sim_control_jitter_us=(uint32_t)read_env_signed("HOST_CONTROL_JITTER_US",0,0,50000);
    sim_trace_interval_us=(uint32_t)read_env_signed("HOST_TRACE_INTERVAL_US",100000,10000,100000);
    sim_battery_mv=(uint32_t)read_env_signed("HOST_BATTERY_MV",8000,6000,8500);
    sim_sigma_b=read_env_signed("HOST_SENSOR_SIGMA_B_MM",optical_sigma_mm,1,10);
    sim_sigma_d=read_env_signed("HOST_SENSOR_SIGMA_D_MM",optical_sigma_mm,1,10);
    sim_cup_reaction=read_env_signed("HOST_CUP_REACTION",.08,0,.5);
    sim_cup_shadow=read_env_signed("HOST_CUP_SHADOW",2,0,20);
    sim_front_extra_mm=read_env_signed("HOST_FRONT_EXTRA_MM",0,0,30);
    sim_no_tangent=read_env_signed("HOST_NO_TANGENT",0,0,1)!=0;
}
static void sim_setup_cups(void){
    const char *radiuses[]={"HOST_RED_CUP_RADIUS_MM","HOST_GRID_CUP_RADIUS_MM"};
    const char *xs[]={"HOST_RED_CUP_X_PX","HOST_GRID_CUP_X_PX"};
    const char *ys[]={"HOST_RED_CUP_Y_PX","HOST_GRID_CUP_Y_PX"};
    for(int i=0;i<2;i++){
        double r=read_env_signed(radiuses[i],0,0,60);
        if(r==0)continue;
        double cx=read_env_signed(xs[i],0,0,2000),cy=read_env_signed(ys[i],0,0,2000);
        sim_cups[i]=(SimCup){.x=(cx-origin_x)*4,.y=(origin_y-cy)*4,.radius=r,.min_clearance=1e9};
        sim_cups[i].x0=sim_cups[i].x;sim_cups[i].y0=sim_cups[i].y;
        sim_cups_enabled=true;
    }
}
/* Closest point and outward normal for a disk against the union of the
 * provisional body/wheel/sensor boxes, in robot coordinates. */
static double sim_cup_distance(SimCup *cup,double px,double py,double ph,double *nf,double *nl,double *cf,double *cl){
    double co=cos(ph),si=sin(ph),dx=cup->x-px,dy=cup->y-py;
    double f=dx*co+dy*si,l=-dx*si+dy*co;
    const double boxes[][4]={
        {-68,fmax(63,sensor_forward+15)+sim_front_extra_mm,-56,56},{-44,44,-84,-60},{-44,44,60,84},
        {sensor_forward-12,sensor_forward+12,sensor_half_spacing_mm-12,sensor_half_spacing_mm+12},
        {sensor_forward-12,sensor_forward+12,-sensor_half_spacing_mm-12,-sensor_half_spacing_mm+12}
    };
    double best=1e9;
    for(unsigned i=0;i<sizeof boxes/sizeof boxes[0];i++){
        double a=boxes[i][0],b=boxes[i][1],c=boxes[i][2],d=boxes[i][3];
        double nearf=sim_clip(f,a,b),nearl=sim_clip(l,c,d);
        double vf=f-nearf,vl=l-nearl,dist=hypot(vf,vl);
        if(dist>1e-9){vf/=dist;vl/=dist;}
        else{
            double edges[]={f-a,b-f,l-c,d-l};int e=0;
            for(int j=1;j<4;j++)if(edges[j]<edges[e])e=j;
            dist=-edges[e];vf=e==0?-1:e==1?1:0;vl=e==2?-1:e==3?1:0;
            nearf=f-vf*dist;nearl=l-vl*dist;
        }
        if(dist<best){best=dist;*nf=vf;*nl=vl;*cf=nearf;*cl=nearl;}
    }
    return best;
}
/* At each physics substep, find collision from predicted body pose, move
 * the light cup away from the body, reduce approach velocity and apply a
 * bounded reaction moment. Does not teleport the robot or serve as a
 * control input; exact dynamics and cup dimensions remain hypotheses. */
static void sim_cup_step(double *v,double *w,double dt){
    if(!sim_cups_enabled)return;
    for(int i=0;i<2;i++){
        SimCup *cup=&sim_cups[i];if(cup->radius<=0)continue;
        double ph=heading+*w*dt,px=x+*v*cos(heading+*w*dt/2)*dt,py=y+*v*sin(heading+*w*dt/2)*dt;
        double nf,nl,cf,cl,dist=sim_cup_distance(cup,px,py,ph,&nf,&nl,&cf,&cl);
        double clearance=dist-cup->radius;
        cup->min_clearance=fmin(cup->min_clearance,clearance);
        if(clearance<0){
            if(!cup->in_contact){cup->episodes++;fprintf(stderr,"HOST CUP_CONTACT index=%d t_us=%u x_mm=%.3f y_mm=%.3f\n",i,clock_us,cup->x,cup->y);}
            cup->in_contact=true;cup->contact_steps++;
            double push=-clearance+.001,co=cos(ph),si=sin(ph);
            cup->x+=push*(nf*co-nl*si);cup->y+=push*(nf*si+nl*co);cup->travel+=push;
            double approach=fmax(0.,(*v-*w*cl)*nf+(*w*cf)*nl);
            if((*v)*nf>0)*v*=1.-sim_cup_reaction*fabs(nf);
            double moment=(cf*nl-cl*nf)/100.;
            *w-=sim_clip(sim_cup_reaction*approach*moment/120.,-.10,.10);
        }else cup->in_contact=false;
    }
}
static double sim_cup_light(double sx,double sy){
    double d=0;
    for(int i=0;i<2;i++)if(sim_cups[i].radius>0){
        double gap=fmax(0.,hypot(sx-sim_cups[i].x,sy-sim_cups[i].y)-sim_cups[i].radius);
        d-=sim_cup_shadow*exp(-gap*gap/(2*18.*18.));
    }
    return d;
}
static void sim_report_cups(void){
    for(int i=0;i<2;i++){
        SimCup *c=&sim_cups[i];if(c->radius<=0)continue;
        printf("CUP,%d,%.3f,%u,%u,%.6f,%.6f,%.6f,%.6f,%.6f\n",i,c->radius,c->episodes,c->contact_steps,
            c->x0,c->y0,c->x,c->y,c->min_clearance);
    }
}
#endif
