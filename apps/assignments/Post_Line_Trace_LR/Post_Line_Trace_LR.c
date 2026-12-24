/*
 * Post_Line_Trace_LR — independent L/R hardware trial, integrated policy 9 port.
 * C force sensor: start/release and emergency stop; Hub center cancels during run.
 * Coordinates: v in mm/s, angular velocity in rad/s (positive CCW).
 * Nominal geometry and optical profile are provisional, NOT surveyed/field measured.
 * The v6 60/24 mm/s scan, multi-height pulse centres, gyro bias refresh and
 * bounded color-intersection recovery are ported from the integrated policy.
 * Build with POST_TRACE_HOST for a callback interface to the existing Python plant.
 */
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>

#define POST_GRID_POLICY 9

#define PI 3.14159265358979323846
#define RAD(x) ((x)*PI/180.0)
#define DEG(x) ((x)*180.0/PI)
#define TRACK 144.0
#define WHEEL 88.0
#define PITCH 270.7470315
/* SPIKE Prime 45605 / 37308: LDraw body envelope, 3-stud mount.
 * Footprint estimate at a 16 mm working distance, NOT measured on this robot.
 * 14 mm nominal = 4 sigma of the central Gaussian; 12..16 mm uncertainty.
 * Keep live white/black calibration; no assumption that the actual height is 16 mm. */
#define COLOR_SENSOR_SPACING_MM   24.0
#define COLOR_SENSOR_BODY_X10_MM  236
#define COLOR_SENSOR_BODY_Y10_MM  240
#define COLOR_SENSOR_BODY_Z10_MM  232
#define COLOR_SENSOR_REFERENCE_HEIGHT_MM 16
#define COLOR_SENSOR_FOOTPRINT_MIN_MM 12
#define COLOR_SENSOR_FOOTPRINT_NOMINAL_MM 14
#define COLOR_SENSOR_FOOTPRINT_MAX_MM 16
#define COLOR_SENSOR_SAMPLE_HZ 100U
#define COLOR_LINE_WIDTH_MM 20
#define SPACING COLOR_SENSOR_SPACING_MM
#define GRID_SPEED 40.0
#define REVERSE_SPEED 32.0
#define TURN_SPEED RAD(45.0)
#define N_HISTORY 180
/* At 24 mm/s and 100 Hz, a 20 mm stripe plus a 16 mm optical
 * footprint can need 150 samples even before tails and deceleration.
 * Provision 240 samples, retain independent 55 mm travel and peak-width gates. */
#define N_PULSE 240

typedef struct {
    double t, enc, yaw, dark[2], vl, vr;
    int red[2], colored[2];
    double sample_t[2];
    bool sample_time_valid; /* Controller-call midpoint, not sensor capture time. */
} Observation;
typedef int (*SampleFn)(double v, double w, Observation *o);
typedef double (*GyroRateFn)(void);
typedef void (*StageFn)(const char *stage, int x, int y, int retry);
typedef struct {
    int x,y,retries;
    double time, correction, delta_ms;
    const char *reason;
} Result;
typedef struct { double p,q,x,enc; } Fit;
typedef struct { double t,s,d; int color; } Sample;
typedef struct {
    int state,n,whites;
    double base;
    Sample data[N_PULSE];
} Pulse;
typedef struct {
    Observation o;
    Result r;
    SampleFn read;
    StageFn stage;
    GyroRateFn gyro_rate;
    double *gyro_bias;
    int side;
    double forward, offset, origin, start_time, last_anchor, stall_start;
    Fit hist[N_HISTORY];
    Pulse pulse[2];
} Trial;
/* Static memory avoids the 4 KiB standard SPIKE-RT task stack. Non-reentrant. */
static Trial trial;
static double clip(double x,double a,double b){return x<a?a:x>b?b:x;}
/* v6: a dark near-neutral sample with small absolute channel offsets is
 * not a colored intersection. Keep the original relative chroma gate. */
static inline bool post_color_chroma(double hi,double delta,double calibration_span){
    return hi>30.72 && delta/hi>=.20 &&
        delta>=fmax(30.0,.045*calibration_span*10.24);
}
/* v6: local gyro/encoder rate fusion, with disagreement fallback.
 * A stationary wheel gate reduces noise accumulation, not external-push error. */
static inline double post_fused_rate(double gyro,double bias,double vl,double vr){
    double gy=gyro-bias,en=DEG((vr-vl)/TRACK),rate=gy;
    if(fabs(gy-en)<8.){
        /* Rolling odometry is more reliable during steady common-mode
           traverse than during a pivot/slip. Preserve gyro fallback. */
        double w=(vl*vr>0&&fmin(fabs(vl),fabs(vr))>12.&&fabs(vl-vr)<15.)?.70:.25;
        rate=(1.-w)*gy+w*en;
    }
    if(fmax(fabs(vl),fabs(vr))<.35 && fabs(gy)<5.)rate=0.;
    return rate;
}
static inline double post_integrate_rate(double yaw,double rate,double dt,
                                         double *previous,bool *started){
    yaw+=RAD(*started?.5*(*previous+rate):rate)*dt;
    *started=true;*previous=rate;
    return yaw;
}
static bool fail(Trial *c,const char *reason){if(!c->r.reason)c->r.reason=reason;return false;}
static void stage(Trial *c,const char *label,int retry){
    if(c->stage)c->stage(label,c->r.x,c->r.y,retry);
}
static bool step(Trial *c,double v,double w){
    if(!c->read(v,w,&c->o))return fail(c,"sensor_or_user_stop");
    Observation *o=&c->o;
    if(!isfinite(o->t)||!isfinite(o->enc)||!isfinite(o->yaw)||
       !isfinite(o->dark[0])||!isfinite(o->dark[1])||
       !isfinite(o->vl)||!isfinite(o->vr))return fail(c,"invalid_sample");
    if(o->t-c->start_time>180.0)return fail(c,"run_timeout");
    double cmd=fmax(fabs(v-TRACK*w/2),fabs(v+TRACK*w/2));
    if(cmd>12 && fmax(fabs(o->vl),fabs(o->vr))<2.0){
        if(c->stall_start<0)c->stall_start=o->t;
        if(o->t-c->stall_start>1.0)return fail(c,"motor_stall");
    }else c->stall_start=-1;
    return true;
}
static bool stop(Trial *c){
    double start=c->o.t; int stable=0;
    for(int k=0;k<150;k++){
        if(!step(c,0,0))return false;
        if(fmax(fabs(c->o.vl),fabs(c->o.vr))<1.5){
            if(++stable>=3)return true;
        }else stable=0;
        if(c->o.t-start>1.5)break;
    }
    return fail(c,"brake_timeout");
}
/* Brake immediately on the first red sample; confirm red while braking,
 * never by commanding additional travel. A transient fails safe. */
static bool red_stop(Trial *c){
    double start=c->o.t,enc=c->o.enc;int stable=0,consecutive=1;bool confirmed=false;
    for(int k=0;k<150;k++){
        if(!step(c,0,0))return false;
        if(c->o.red[0]||c->o.red[1]){if(++consecutive>=3)confirmed=true;}
        else consecutive=0;
        if(fabs(c->o.enc-enc)>120)return fail(c,"red_brake_distance");
        if(fmax(fabs(c->o.vl),fabs(c->o.vr))<1.5){
            if(++stable>=3&&confirmed)return true;
        }else stable=0;
        if(c->o.t-start>1.5)break;
    }
    return fail(c,confirmed?"red_brake_timeout":"red_unconfirmed");
}
static bool turn(Trial *c,double delta,const char *label){
    stage(c,label,0);
    if(!stop(c))return false;
    double target=c->o.yaw+delta,start=c->o.t;
    for(int k=0;k<1200;k++){
        double e=target-c->o.yaw;
        double rate=(c->o.vr-c->o.vl)/TRACK;
        if(fabs(e)<RAD(1.25)){
            if(!stop(c))return false;
            e=target-c->o.yaw;
            if(fabs(e)<RAD(.40))return true;
            /* Use a short, bounded command above the hypothetical shaft
             * dead zone (12 deg/s body yaw ~10 deg/s shaft).
             * Actual pulse travel is checked after braking. */
            double duration=clip(fabs(e)/RAD(12.)*.85,.025,.12);
            double t=c->o.t;
            do{if(!step(c,0,copysign(RAD(12.),e)))return false;}
            while(c->o.t-t<duration && fabs(target-c->o.yaw)>RAD(.16));
            if(!stop(c))return false;
            if(fabs(target-c->o.yaw)<RAD(.40))return true;
        }else{
            double w=clip(4.8*e-.45*rate,-TURN_SPEED,TURN_SPEED);
            /* Do not allow the approach command to stick in the dead zone. */
            if(fabs(w)<RAD(9.) && fabs(e)>RAD(1.25))w=copysign(RAD(9.),e);
            if(!step(c,0,w))return false;
        }
        if(c->o.t-start>12)break;
    }
    return fail(c,"turn_timeout");
}
static bool move(Trial *c,double dist,const char *label){
    stage(c,label,0);
    if(!stop(c))return false;
    double ref=c->o.yaw,start=c->o.enc,t=c->o.t,sign=dist>=0?1:-1;
    for(int k=0;k<1800;k++){
        double rem=(start+dist-c->o.enc)*sign;
        if(rem<1.0)return stop(c);
        if(fabs(c->o.yaw-ref)>RAD(7))return fail(c,"move_heading");
        if(!step(c,sign*fmin(GRID_SPEED,fmax(10.,rem*5.0)),
                 clip(4.5*(ref-c->o.yaw),-RAD(35),RAD(35))))return false;
        if(c->o.t-t>18)break;
    }
    return fail(c,"move_timeout");
}
/* Nominal 14 mm footprint: sigma=3.5 mm, 20 mm stripe, provisional 0.2
 * broad surround. Same calibrated-hypothesis lookup as before; do not
 * impose this response on real RGB data. White/black endpoints are live. */
static const float flank[261]={
    1.00000000f, 0.99998826f, 0.99995297f, 0.99989389f, 0.99981064f, 0.99970267f, 0.99956927f, 0.99940961f, 0.99922266f, 0.99900727f,
    0.99876211f, 0.99848571f, 0.99817643f, 0.99783250f, 0.99745198f, 0.99703278f, 0.99657265f, 0.99606921f, 0.99551990f, 0.99492204f,
    0.99427280f, 0.99356917f, 0.99280805f, 0.99198616f, 0.99110010f, 0.99014633f, 0.98912119f, 0.98802088f, 0.98684148f, 0.98557897f,
    0.98422921f, 0.98278795f, 0.98125084f, 0.97961346f, 0.97787129f, 0.97601973f, 0.97405413f, 0.97196978f, 0.96976192f, 0.96742576f,
    0.96495647f, 0.96234923f, 0.95959920f, 0.95670158f, 0.95365156f, 0.95044439f, 0.94707538f, 0.94353989f, 0.93983339f, 0.93595143f,
    0.93188967f, 0.92764392f, 0.92321013f, 0.91858440f, 0.91376303f, 0.90874251f, 0.90351954f, 0.89809104f, 0.89245420f, 0.88660644f,
    0.88054549f, 0.87426934f, 0.86777631f, 0.86106503f, 0.85413446f, 0.84698391f, 0.83961305f, 0.83202193f, 0.82421095f, 0.81618094f,
    0.80793309f, 0.79946902f, 0.79079074f, 0.78190070f, 0.77280174f, 0.76349714f, 0.75399060f, 0.74428623f, 0.73438857f, 0.72430258f,
    0.71403360f, 0.70358742f, 0.69297020f, 0.68218848f, 0.67124919f, 0.66015962f, 0.64892742f, 0.63756057f, 0.62606737f, 0.61445642f,
    0.60273662f, 0.59091711f, 0.57900730f, 0.56701681f, 0.55495547f, 0.54283328f, 0.53066040f, 0.51844711f, 0.50620380f, 0.49394093f,
    0.48166904f, 0.46939867f, 0.45714036f, 0.44490464f, 0.43270199f, 0.42054279f, 0.40843733f, 0.39639578f, 0.38442815f, 0.37254427f,
    0.36075377f, 0.34906607f, 0.33749034f, 0.32603546f, 0.31471007f, 0.30352248f, 0.29248069f, 0.28159235f, 0.27086478f, 0.26030492f,
    0.24991935f, 0.23971424f, 0.22969540f, 0.21986819f, 0.21023761f, 0.20080820f, 0.19158412f, 0.18256908f, 0.17376639f, 0.16517893f,
    0.15680916f, 0.14865914f, 0.14073051f, 0.13302450f, 0.12554195f, 0.11828331f, 0.11124866f, 0.10443770f, 0.09784977f, 0.09148387f,
    0.08533866f, 0.07941249f, 0.07370340f, 0.06820913f, 0.06292715f, 0.05785467f, 0.05298865f, 0.04832583f, 0.04386272f, 0.03959564f,
    0.03552073f, 0.03163397f, 0.02793119f, 0.02440808f, 0.02106021f, 0.01788305f, 0.01487200f, 0.01202237f, 0.00932942f, 0.00678836f,
    0.00439437f, 0.00214262f, 0.00002828f, -0.00195350f, -0.00380752f, -0.00553858f, -0.00715141f, -0.00865073f, -0.01004116f, -0.01132730f,
    -0.01251365f, -0.01360464f, -0.01460460f, -0.01551780f, -0.01634839f, -0.01710042f, -0.01777785f, -0.01838452f, -0.01892416f, -0.01940041f,
    -0.01981677f, -0.02017663f, -0.02048326f, -0.02073984f, -0.02094939f, -0.02111486f, -0.02123904f, -0.02132464f, -0.02137424f, -0.02139031f,
    -0.02137521f, -0.02133118f, -0.02126039f, -0.02116486f, -0.02104654f, -0.02090727f, -0.02074880f, -0.02057278f, -0.02038077f, -0.02017426f,
    -0.01995463f, -0.01972320f, -0.01948119f, -0.01922978f, -0.01897005f, -0.01870301f, -0.01842962f, -0.01815077f, -0.01786729f, -0.01757996f,
    -0.01728950f, -0.01699657f, -0.01670180f, -0.01640576f, -0.01610899f, -0.01581197f, -0.01551515f, -0.01521895f, -0.01492375f, -0.01462990f,
    -0.01433771f, -0.01404748f, -0.01375946f, -0.01347390f, -0.01319101f, -0.01291099f, -0.01263400f, -0.01236020f, -0.01208973f, -0.01182271f,
    -0.01155924f, -0.01129942f, -0.01104332f, -0.01079101f, -0.01054255f, -0.01029798f, -0.01005734f, -0.00982066f, -0.00958795f, -0.00935923f,
    -0.00913451f, -0.00891378f, -0.00869705f, -0.00848429f, -0.00827550f, -0.00807065f, -0.00786972f, -0.00767270f, -0.00747953f, -0.00729021f,
    -0.00710468f, -0.00692291f, -0.00674487f, -0.00657052f, -0.00639980f, -0.00623268f, -0.00606911f, -0.00590906f, -0.00575246f, -0.00559927f,
    -0.00544945f,
};
static double inverse_outer(double darkness){
    int lo=0,hi=260;
    while(hi-lo>1){int m=(lo+hi)/2;if(flank[m]>darkness)lo=m;else hi=m;}
    return -.05*(lo+hi);
}
/* Absolute heading is unknown: fit small initial yaw offset from the optical
 * edge / measured encoder displacement, exactly as in the simulation design.
 * Use only the newest bounded window and sufficient travel excitation. */
static void fit_offset(Trial *c,int n,bool reverse){
    double mp=0,mq=0,mx=0;for(int j=0;j<n;j++){mp+=c->hist[j].p;mq+=c->hist[j].q;mx+=c->hist[j].x;}
    mp/=n;mq/=n;mx/=n;
    /* Reduce residual to six sums, avoiding 65*n trigonometric evaluations. */
    double pp=0,qq=0,pq=0,px=0,qx=0,xx=0;
    for(int j=0;j<n;j++){
        double p=c->hist[j].p-mp,q=c->hist[j].q-mq,x=c->hist[j].x-mx;
        pp+=p*p;qq+=q*q;pq+=p*q;px+=p*x;qx+=q*x;xx+=x*x;
    }
    double best=0,bs=1e100;
    for(int j=-32;j<=32;j++){
        double z=RAD(j*.25),a=cos(z),b=sin(z);
        double score=pp*a*a+qq*b*b+2*pq*a*b-2*px*a-2*qx*b+xx;
        if(score<bs){bs=score;best=z;}
    }
    double alpha=reverse?.13:.45;c->offset=(1-alpha)*c->offset+alpha*best;
}
static bool trace(Trial *c,bool reverse){
    stage(c,reverse?"reverse_trace":"entry_trace",0);
    bool active=(c->side==1)==reverse;
    double lat=active?SPACING/2:-SPACING/2;
    double target=c->origin+(reverse?c->side*PI:0);
    double v=reverse?-REVERSE_SPEED:145.,start=c->o.enc,last=c->o.enc,t=c->o.t;
    int n=0,clear=0,seen=0;
    double a=0,b=0;
    for(int k=0;k<1800;k++){
        Observation *o=&c->o;
        double dark=active?o->dark[0]-o->dark[1]:o->dark[1]-o->dark[0];
        bool red=o->red[0]||o->red[1];
        double ds=o->enc-last;last=o->enc;
        double yaw=o->yaw-c->origin+PI/2.;
        a+=ds*cos(yaw);b+=ds*sin(yaw);
        if(!red){if(clear<100)clear++;}
        if(dark>.10&&!red&&seen<10)seen++;
        if(red&&seen>=2&&(!reverse||clear>=4)){
            /* Brake in the first detecting control cycle; no extra forward step. */
            return red_stop(c);
        }
        if(dark>.17&&dark<.90&&!red){
            double p=c->side*(a+c->forward*cos(yaw)-lat*sin(yaw));
            double q=c->side*(-b-c->forward*sin(yaw)-lat*cos(yaw));
            if(n==N_HISTORY){memmove(c->hist,c->hist+1,(N_HISTORY-1)*sizeof(Fit));n--;}
            c->hist[n++]=(Fit){p,q,inverse_outer(dark),o->enc};
            if(k%15==0&&n>20&&fabs(c->hist[n-1].enc-c->hist[0].enc)>(reverse?35:55))
                fit_offset(c,n,reverse);
        }
        double err=red?0:clip(inverse_outer(clip(dark,.015,.98))+(reverse?5.:10.),-9,9);
        double w=c->side*.034*err-3.9*(o->yaw-(target-c->offset));
        if(!step(c,(dark>.14||reverse)?v:75.,clip(w,-RAD(70),RAD(70))))return false;
        if(fabs(c->o.enc-start)>(reverse?350:620)||c->o.t-t>18)break;
    }
    return fail(c,reverse?"red2_not_seen":"red1_not_seen");
}
static bool pulse_add(Trial *c,Pulse *p,double t,double s,double d,int color){
    if(p->n>=N_PULSE)return fail(c,"pulse_too_long");
    p->data[p->n++]=(Sample){t,s,d,color};return true;
}
static bool observe_pulse(Trial *c,Pulse *p,int j,double progress,double gate){
    Observation *o=&c->o; double d=o->dark[j];int color=o->colored[j];
    double sample_t=o->sample_time_valid?o->sample_t[j]:o->t;
    double sample_s=o->enc+.5*(o->vl+o->vr)*(sample_t-o->t);
    if(p->state==0){
        if(d<.24&&!color){if(p->whites<100)p->whites++;p->base=.9*p->base+.1*d;}
        if(p->whites>=4&&d-p->base>.26&&!color&&progress>=gate){
            p->state=1;
            if(!pulse_add(c,p,sample_t,sample_s,p->base,0))return false;
            if(!pulse_add(c,p,sample_t,sample_s,d,color))return false;
        }
    }else if(p->state==1){
        if(!pulse_add(c,p,sample_t,sample_s,d,color))return false;
        if(d-p->base<.14)p->state=2;
    }
    return true;
}
static bool peak(Trial *c,Pulse *p,double *position,double *time){
    double lo=1e6,hi=-1e6;
    for(int i=0;i<p->n;i++){lo=fmin(lo,p->data[i].d);hi=fmax(hi,p->data[i].d);}
    double threshold=lo+.48*(hi-lo),ws=0,ps=0,ts=0,first=0,last=0;int n=0;
    for(int i=0;i<p->n;i++){
        Sample *z=&p->data[i]; double w=z->d-threshold;
        if(z->color&&z->d>lo+.75*(hi-lo))return fail(c,"colored_crossing");
        if(w>0){if(!n)first=z->s;last=z->s;n++;ws+=w;ps+=w*z->s;ts+=w*z->t;}
    }
    if(n<3||hi-lo<.40||ws<=0)return fail(c,"weak_pulse");
    if(last-first<=7||last-first>=COLOR_LINE_WIDTH_MM+COLOR_SENSOR_FOOTPRINT_MAX_MM+8)return fail(c,"pulse_width");
    *position=ps/ws;*time=ts/ws;return true;
}
/* Re-estimate stationary bias without resetting the integrated yaw. The
 * gyro-rate callback provides a measured sensor sample, never the true pose. */
static bool refresh_bias(Trial *c){
    if(!c->gyro_rate || !c->gyro_bias)return fail(c,"stationary_bias_unavailable");
    if(!stop(c))return false;
    double sum=0;int n=0;
    for(int k=0;k<200;k++){
        if(!step(c,0,0))return false;
        if(fmax(fabs(c->o.vl),fabs(c->o.vr))<.35 && k>=12){
            double rate=c->gyro_rate();
            if(isfinite(rate)){sum+=rate;n++;}
        }
        if(n>=45)break;
    }
    if(n<45)return fail(c,"stationary_bias_unavailable");
    double estimate=sum/n;
    if(fabs(estimate-*c->gyro_bias)>2.0)return fail(c,"stationary_bias_outlier");
    *c->gyro_bias=estimate;
    stage(c,"gyro_recalibrated",0);
    return true;
}
static double entry_bad_anchor,entry_inward_mm;
static double scan_hist_t[2200],scan_hist_yaw[2200];
static bool robust_peak(Trial *c,Pulse *p,double *position,double *time){
    double dummy_pos,dummy_time;
    if(!peak(c,p,&dummy_pos,&dummy_time))return false; // original color/width/strength gates
    double lo=1e9,hi=-1e9;
    for(int i=0;i<p->n;i++){lo=fmin(lo,p->data[i].d);hi=fmax(hi,p->data[i].d);}
    /* Time-integrated centroids reduce sensitivity to repeated encoder counts
     * and average all samples rather than picking a few noisy crossings.
     * Several relative levels reduce sensitivity to absolute contrast. */
    double pos=0,tm=0;int n=0;
    for(int k=0;k<3;k++){
        double h=lo+(.42+.11*k)*(hi-lo);
        double ps=0,ts=0,ws=0;
        for(int i=1;i<p->n;i++){
            Sample u=p->data[i-1],v=p->data[i];
            double dt=v.t-u.t;
            if(dt<=0)continue;
            // Use temporal quadrature, rather than quantized ds weighting.
            double w0=fmax(0.,u.d-h)*dt*.5,w1=fmax(0.,v.d-h)*dt*.5;
            ps+=w0*u.s+w1*v.s;ts+=w0*u.t+w1*v.t;ws+=w0+w1;
        }
        if(ws>0){pos+=ps/ws;tm+=ts/ws;n++;}
    }
    if(n<2){*position=dummy_pos;*time=dummy_time;return true;}
    *position=pos/n;*time=tm/n;return true;
}
/* Motion controller deliberately decelerates before line detection.
 * 40/55 mm/s on open floor; 24 mm/s through the stripe. Retry from ~40 mm
 * ahead of line, at the SAME measurement speed, not creeping indefinitely. */
static bool robust_window(Trial *c,bool axis_x,int num,bool local,double initial_gate){
    double budget=local?180.:(num==1?(axis_x?600.:315.):390.);
    for(int attempt=0;attempt<5;attempt++){
        stage(c,axis_x?(local?"x_remeasure":"x_measure"):"y_measure",attempt);
        if(!refresh_bias(c))return false;
        const double ref=c->o.yaw,start=c->o.enc,time=c->o.t;
        memset(c->pulse,0,sizeof(c->pulse));
        for(int j=0;j<2;j++)c->pulse[j].base=c->o.dark[j];
        bool seen=false;int color_ticks=0;
        /* Static bounded workspace: not on the 4 KiB task stack. */
        int hist_n=0;
        entry_bad_anchor=INFINITY;
        const double gate=(attempt||local)?16.:initial_gate;
        // Pitch and distance gate derived from observed previous line, not
        // absolute map coordinates. Slow only in approximate measurement zone.
        double slow_at=(attempt||local)?0.:(num==1?(axis_x?initial_gate+125.:fmax(0.,initial_gate+38.)):215.);
        for(int k=0;k<2200;k++){
            double progress=c->o.enc-start;
            double speed=(progress>=slow_at||c->pulse[0].state||c->pulse[1].state)?24.:60.0;
            if(!step(c,speed,clip(6.0*(ref-c->o.yaw),-RAD(30),RAD(30))))return false;
            progress=c->o.enc-start;
            scan_hist_t[hist_n]=c->o.t;scan_hist_yaw[hist_n++]=c->o.yaw;
            for(int j=0;j<2;j++)if(!observe_pulse(c,&c->pulse[j],j,progress,gate))return false;
            double first=INFINITY;
            for(int j=0;j<2;j++)if(c->pulse[j].n>=2)first=fmin(first,c->pulse[j].data[0].s);
            if(isfinite(first)&&c->o.enc-first>55.){entry_bad_anchor=first;return fail(c,"pulse_too_long");}
            bool color=false;
            if(progress>=gate)for(int j=0;j<2;j++)
                if(c->o.colored[j]&&c->o.dark[j]-c->pulse[j].base>.16)color=true;
            if(axis_x&&color){
                if(++color_ticks>=3){entry_bad_anchor=fmin(first,c->o.enc);return fail(c,"colored_crossing");}
            }else color_ticks=0;
            if(fabs(c->o.yaw-ref)>RAD(4))return fail(c,"heading_changed");
            if(c->pulse[0].state==2&&c->pulse[1].state==2){seen=true;break;}
            if(progress>budget||c->o.t-time>(local?12:22))break;
        }
        if(!seen)return fail(c,"line_not_seen");
        double a,b,ta,tb;
        if(!robust_peak(c,&c->pulse[0],&a,&ta)||!robust_peak(c,&c->pulse[1],&b,&tb))return false;

        /* Fit travel rate over the common scan from the encoder observations;
           suppress per-count quantization rather than assuming 24 mm/s.
           Restrict the fit to the central parts of both pulses. If speed
           changes significantly, retain the original distance estimate. */
        double mt=0,ms=0,tt=0,ts=0,sq=0;int nn=0;
        for(int j=0;j<2;j++){
            Pulse *p=&c->pulse[j];
            for(int k=1;k<p->n;k++){
                Sample z=p->data[k];
                if(z.d-p->base<.38)continue;
                mt+=z.t;ms+=z.s;nn++;
            }
        }
        if(nn>10){
            mt/=nn;ms/=nn;
            for(int j=0;j<2;j++){
                Pulse *p=&c->pulse[j];
                for(int k=1;k<p->n;k++){
                    Sample z=p->data[k];if(z.d-p->base<.38)continue;
                    tt+=(z.t-mt)*(z.t-mt);ts+=(z.t-mt)*(z.s-ms);
                }
            }
            double slope=ts/fmax(tt,1e-8);
            for(int j=0;j<2;j++){
                Pulse *p=&c->pulse[j];
                for(int k=1;k<p->n;k++){
                    Sample z=p->data[k];if(z.d-p->base<.38)continue;
                    double residual=z.s-ms-slope*(z.t-mt);sq+=residual*residual;
                }
            }
            double dt_delta=slope*(tb-ta);
            if(slope>=15 && slope<=36 && sqrt(sq/nn)<.60 && fabs(dt_delta-(b-a))<.9){
                double centre=(a+b)/2,delta=.25*(b-a)+.75*dt_delta;
                a=centre-delta/2;b=centre+delta/2;
            }
        }
        double centre=(a+b)/2,angle=atan((b-a)/SPACING);
        double midtime=(ta+tb)/2,measure_yaw=c->o.yaw;
        for(int i=1;i<hist_n;i++)if(scan_hist_t[i]>=midtime){
            double f=clip((midtime-scan_hist_t[i-1])/(scan_hist_t[i]-scan_hist_t[i-1]),0,1);
            measure_yaw=scan_hist_yaw[i-1]+f*(scan_hist_yaw[i]-scan_hist_yaw[i-1]);break;
        }
        double target=measure_yaw+angle;
        if(!stop(c))return false;
        c->r.correction=DEG(angle);c->r.delta_ms=(tb-ta)*1000;
        if(fabs(angle)>RAD(22))return fail(c,"angle_unreliable");
        if(fabs(angle)<=RAD(.7)){
            c->last_anchor=centre;if(axis_x)c->r.x++;else c->r.y++;
            stage(c,"cross_accepted",attempt);return true;
        }
        if(attempt==4)break;
        c->r.retries++;
        double back=c->o.enc-centre+(fabs(angle)<RAD(6.)?36.:44.);
        if(back<30||back>150)return fail(c,"retry_back_distance");
        if(!refresh_bias(c)||!move(c,-back,"retry_back")||!refresh_bias(c))return false;
        // Correct against the heading measured AT the waveform, not the
        // heading after the reverse manoeuvre. The latter may have drifted.
        double correction=target-c->o.yaw;
        if(fabs(correction)>RAD(22))return fail(c,"angle_unreliable");
        if(!turn(c,correction,"retry_align"))return false;
        budget=130.;
    }
    return fail(c,"retry_limit");
}

static bool recoverable_entry_reason(const char *s){
    return s&&(!strcmp(s,"pulse_too_long")||!strcmp(s,"colored_crossing")||
           !strcmp(s,"weak_pulse")||!strcmp(s,"pulse_width")||!strcmp(s,"line_not_seen"));
}
static bool first_cross_recover(Trial *c){
    entry_inward_mm=0;
    if(robust_window(c,true,1,false,260.))return true;
    for(int i=0;i<2;i++){
        const char *reason=c->r.reason;
        if(!recoverable_entry_reason(reason))return false;
        // An actual measured waveform must anchor the retry.
        double first=entry_bad_anchor;
        for(int j=0;j<2;j++)if(c->pulse[j].n>=2)
            first=fmin(first,c->pulse[j].data[0].s);
        if(!isfinite(first))return false;
        c->r.reason=NULL;
        if(!stop(c))return false;
        double retreat=c->o.enc-first+70.;
        if(retreat<35||retreat>220)return fail(c,"entry_recovery_bounds");
        c->r.retries++;
        if(!move(c,-retreat,"entry_recovery_back")||
           !turn(c,c->side*PI/2,"entry_shift_turn"))return false;
        double before=c->o.enc;
        double shift;
        {
            const double cap=.30*PITCH;
            double desired=(i==0 && !strcmp(reason,"colored_crossing") && entry_inward_mm<1.)?48.:28.;
            shift=fmin(desired,cap-entry_inward_mm);
            if(shift<18.)return fail(c,"entry_recovery_bounds");
        }
        if(!move(c,shift,"entry_shift_interior"))return false;
        entry_inward_mm+=fmax(0.,c->o.enc-before);
        /* First-line colored crossing means the bottom-row approach may
         * be angled toward its outer corner. Aim modestly inward on the
         * retry, before using valid dual-sensor waveform alignment. */
        double inward=(i==0 && !strcmp(reason,"colored_crossing"))?RAD(6.):0.;
        if(!turn(c,-c->side*(PI/2-inward),"entry_shift_restore"))return false;
        if(robust_window(c,true,1,true,27.))return true;
    }
    return false;
}

/* Each measured interior shift consumes part of the initial distance to
 * the first horizontal line. Rebase only the arming gate; the same
 * three distinct horizontal lines and peak criteria remain mandatory. */
static bool first_y_after_entry_shift(Trial *c){
    double gate=fmax(25.,85.-entry_inward_mm);
    return robust_window(c,false,1,false,gate);
}

/* Same bounded, sensor-anchored recovery for later vertical lines, only for
 * invalid measured waveforms. The line counter is not advanced on failure.
 * The cumulative shift budget is ~56 mm for policy 7/8, or 0.30 grid pitch
 * for policy 9; each next move is limited by measured prior shifts. */
static bool later_x_recover(Trial *c,int num){
    if(robust_window(c,true,num,false,155.))return true;
    for(int i=0;i<2 && entry_inward_mm<(.30*PITCH-18.);i++){
        const char *reason=c->r.reason;
        if(!recoverable_entry_reason(reason))return false;
        double first=entry_bad_anchor;
        for(int j=0;j<2;j++)if(c->pulse[j].n>=2)first=fmin(first,c->pulse[j].data[0].s);
        if(!isfinite(first))return false;
        c->r.reason=NULL;if(!stop(c))return false;
        double retreat=c->o.enc-first+70.;
        if(retreat<35||retreat>220)return fail(c,"entry_recovery_bounds");
        c->r.retries++;
        if(!move(c,-retreat,"entry_recovery_back")||!turn(c,c->side*PI/2,"entry_shift_turn"))return false;
        double before=c->o.enc;
        double shift=fmin(28.,.30*PITCH-entry_inward_mm);
        if(shift<18.)return fail(c,"entry_recovery_bounds");
        if(!move(c,shift,"entry_shift_interior"))return false;
        entry_inward_mm+=fmax(0.,c->o.enc-before);
        if(!turn(c,-c->side*PI/2,"entry_shift_restore"))return false;
        if(robust_window(c,true,num,true,27.))return true;
    }
    return false;
}
static bool centre(Trial *c,const char *label){
    /* Offset toward the grid interior, away from the outside-corner cup.
     * Anchor remains the measured fourth line; no truth pose or cup sensor. */
    double back=c->o.enc-c->last_anchor+PITCH/2-c->forward;
    if(c->side==-1 && !strcmp(label,"back_into_goal_column"))back+=15.0;
    if(back<=30||back>=220)return fail(c,"invalid_back_distance");
    return move(c,-back,label);
}
/* Shared measured-grid policy. The caller has already braked on red,
 * re-estimated bias and set a local origin from the final straight. */
static bool post_trace_after_red(Trial *c){
    if(!turn(c,c->side*PI,"pivot180")||!trace(c,true))return false;
    stage(c,"red2_stopped",0);
    if(!refresh_bias(c)||!turn(c,c->side*PI/2,"pivot90_grid"))return false;
    if(!first_cross_recover(c))return false;
    for(int i=2;i<=4;i++)if(!later_x_recover(c,i))return false;
    if(!centre(c,"back_into_goal_column")||!turn(c,c->side*PI/2,"pivot90_goal"))return false;
    if(entry_inward_mm>0){
        if(!first_y_after_entry_shift(c))return false;
        for(int i=2;i<=3;i++)if(!robust_window(c,false,i,false,155.))return false;
    }else for(int i=1;i<=3;i++)if(!robust_window(c,false,i,false,i==1?85.:155.))return false;
    if(!centre(c,"back_into_goal")||!stop(c))return false;
    c->r.reason="complete";stage(c,"complete",0);return true;
}
/* Independent trial still starts on the final black straight. No extra
 * advance is commanded after red. Hardware entry brakes on every return. */
int post_trace_run(int side,double forward,SampleFn sample,StageFn report,
                   GyroRateFn gyro_rate,double *gyro_bias,Result *out){
    Trial *c=&trial;memset(c,0,sizeof(*c));
    c->read=sample;c->stage=report;c->side=side;c->forward=forward;c->stall_start=-1;
    c->gyro_rate=gyro_rate;c->gyro_bias=gyro_bias;
    if((side!=1&&side!=-1)||forward<35||forward>95||!sample||!gyro_rate||!gyro_bias){
        c->r.reason="invalid_config";*out=c->r;return 0;
    }
    if(!step(c,0,0))goto done;
    c->start_time=c->o.t;c->origin=c->o.yaw;
    if(!stop(c)||!trace(c,false))goto done;
    stage(c,"red1_stopped",0);
    if(!refresh_bias(c)||!post_trace_after_red(c))goto done;
done:
    c->r.time=c->o.t-c->start_time;
    if(!c->r.reason)c->r.reason="aborted";
    *out=c->r;
    return strcmp(c->r.reason,"complete")==0;
}

#ifndef POST_TRACE_HOST
#include <kernel.h>
#include <kernel_cfg.h>
#include <t_syslog.h>
#include <stdio.h>
#include <stdarg.h>
#include <syssvc/serial.h>
#include <serial/serial.h>
#include "post_run_log.h"
#include "spike/pup/motor.h"
#include "spike/pup/colorsensor.h"
#include "spike/pup/forcesensor.h"
#include "spike/hub/button.h"
#include "spike/hub/display.h"
#include "spike/hub/speaker.h"
#include "spike/hub/imu.h"

static pup_motor_t *ml,*mr;
static pup_device_t *cs[2],*force;
static double white[2]={82.4,72.1},black[2]={26.4,21.1};
static double gyro_bias,yaw,t_seconds,previous_fused_rate;
static bool fused_rate_started;
static uint32_t last_hrt, post_elapsed_us;
static int32_t enc0l,enc0r;
static double forward_mm=80.0;
static PostRunLog post_log;
static Result last_result;
static int last_side;
static double last_forward, last_white[2], last_black[2];
static char post_csv_buffer[384];
static bool post_csv_ok;
static int16_t post_i16(double x){
    x=clip(x,-32768.,32767.);
    return (int16_t)(x>=0.?fmin(x+.5,32767.):fmax(x-.5,-32768.));
}
static uint16_t post_u16(uint32_t x){return (uint16_t)(x>65535u?65535u:x);}
static uint32_t post_now_us(void){return post_elapsed_us;}

static void brake(void){if(ml)pup_motor_brake(ml);if(mr)pup_motor_brake(mr);}
static uint32_t buttons(void){
    hub_button_t b=0;return hub_button_is_pressed(&b)==PBIO_SUCCESS?(uint32_t)b:0;
}
static void release_buttons(void){
    while(buttons()&(HUB_BUTTON_LEFT|HUB_BUTTON_RIGHT|HUB_BUTTON_CENTER))dly_tsk(20000U);
}
static bool cancelled(void){return pup_force_sensor_touched(force)||(buttons()&HUB_BUTTON_CENTER);}
static bool rgb(int j,double *val,int *red,int *colored,uint16_t *raw){
    pup_color_rgb_t z=pup_color_sensor_rgb(cs[j]);
    if(z.r>1024U||z.g>1024U||z.b>1024U)return false;
    if(raw){raw[0]=z.r;raw[1]=z.g;raw[2]=z.b;}
    double r=z.r,g=z.g,b=z.b,hi=fmax(r,fmax(g,b)),lo=fmin(r,fmin(g,b)),delta=hi-lo;
    *val=(r+g+b)*100./3072.;
    *colored=post_color_chroma(hi,delta,white[j]-black[j]);
    *red=0;
    if(*colored&&hi==r&&delta>0){
        double hue=60.*(g-b)/delta;
        *red=fabs(hue)<15.;
    }
    return true;
}
static bool force_start(void){
    /* No motor movement until a fresh press AND release. Center cancels. */
    while(pup_force_sensor_touched(force)){if(buttons()&HUB_BUTTON_CENTER)return false;dly_tsk(10000U);}
    while(!pup_force_sensor_touched(force)){if(buttons()&HUB_BUTTON_CENTER)return false;dly_tsk(10000U);}
    while(pup_force_sensor_touched(force)){if(buttons()&HUB_BUTTON_CENTER)return false;dly_tsk(10000U);}
    dly_tsk(100000U);
    return !cancelled();
}
static bool calibrate_colors(void){
    double cal[2][2]={{0,0},{0,0}};
    for(int phase=0;phase<2;phase++){
        hub_display_char(phase?'B':'W');
        if(!force_start())return false;
        for(int i=0;i<40;i++){
            if(cancelled())return false;
            for(int j=0;j<2;j++){
                double val;int red,col;
                if(!rgb(j,&val,&red,&col,NULL)||red)return false;
                cal[phase][j]+=val/40.;
            }
            dly_tsk(10000U);
        }
    }
    for(int j=0;j<2;j++)if(cal[0][j]-cal[1][j]<15||cal[0][j]<25)return false;
    for(int j=0;j<2;j++){white[j]=cal[0][j];black[j]=cal[1][j];}
    return true;
}
static bool calibrate_gyro(void){
    brake();hub_display_char('G');double sum=0,sq=0;float a[3];
    for(int i=0;i<125;i++){
        if(cancelled())return false;
        hub_imu_get_angular_velocity(a);
        if(!isfinite(a[2])||fabs(a[2])>5||
           fabs((double)pup_motor_get_speed(ml))>2||fabs((double)pup_motor_get_speed(mr))>2)return false;
        sum+=a[2];sq+=(double)a[2]*a[2];
        dly_tsk(10000U);
    }
    gyro_bias=sum/125.;if(sq/125.-gyro_bias*gyro_bias>1.)return false;
    yaw=0;t_seconds=0;post_elapsed_us=0;last_hrt=(uint32_t)fch_hrt();
    previous_fused_rate=0;fused_rate_started=false;
    enc0l=pup_motor_get_count(ml);enc0r=pup_motor_get_count(mr);
    return true;
}
static bool motor_command(double v,double w){
    if(v==0&&w==0){brake();return true;}
    double dps=360./(PI*WHEEL);
    int32_t l=(int32_t)lround(clip((v-TRACK*w/2)*dps,-320,320));
    int32_t r=(int32_t)lround(clip((v+TRACK*w/2)*dps,-320,320));
    if(pup_motor_set_speed(ml,l)!=PBIO_SUCCESS||pup_motor_set_speed(mr,r)!=PBIO_SUCCESS){brake();return false;}
    return true;
}
static int hardware_sample(double v,double w,Observation *o){
    if(cancelled()||!motor_command(v,w)){brake();return 0;}
    uint32_t elapsed=(uint32_t)((uint32_t)fch_hrt()-last_hrt);
    if(elapsed<10000U)dly_tsk(10000U-elapsed);
    if(cancelled()){brake();return 0;}
    float gyro[3]={0,0,0};
    hub_imu_get_angular_velocity(gyro);
    uint32_t now=(uint32_t)fch_hrt();elapsed=now-last_hrt;last_hrt=now;
    if(elapsed>100000U||!isfinite(gyro[2])||fabs(gyro[2])>720){brake();return 0;}
    post_elapsed_us+=elapsed;
    double dt=elapsed*1e-6;t_seconds+=dt;
    double mm=PI*WHEEL/360.;
    o->t=t_seconds;
    int32_t lc=pup_motor_get_count(ml)-enc0l,rc=pup_motor_get_count(mr)-enc0r;
    int32_t ls=pup_motor_get_speed(ml),rs=pup_motor_get_speed(mr);
    o->enc=mm*((double)lc+(double)rc)/2.;
    o->vl=mm*ls;o->vr=mm*rs;
    double fused_rate=post_fused_rate(gyro[2],gyro_bias,o->vl,o->vr);
    yaw=post_integrate_rate(yaw,fused_rate,dt,&previous_fused_rate,&fused_rate_started);
    o->yaw=yaw;
    o->sample_time_valid=true;
    PostSlowRecord slow={0};
    PostWaveRecord wave={0};
    for(int j=0;j<2;j++){
        double val;
        uint32_t read_started=(uint32_t)fch_hrt();
        if(!rgb(j,&val,&o->red[j],&o->colored[j],slow.rgb[j])){brake();return 0;}
        uint32_t read_finished=(uint32_t)fch_hrt();
        uint32_t offset_us=(uint32_t)(read_started-now)+(uint32_t)(read_finished-read_started)/2U;
        o->sample_t[j]=o->t+offset_us*1e-6;
        o->dark[j]=(white[j]-val)/(white[j]-black[j]);
        uint16_t offset=post_u16(offset_us);
        if(j==0)wave.left_offset_us=offset;else wave.right_offset_us=offset;
    }
    if(post_log.running){
        slow.t_us=post_now_us();
        slow.yaw_x10=post_i16(DEG(yaw)*10.);
        if(slow.t_us>=post_log.next_slow_us){
            slow.count_l=post_i16(lc);slow.count_r=post_i16(rc);
            slow.gyro_x10=post_i16(gyro[2]*10.);slow.bias_x100=post_i16(gyro_bias*100.);
            slow.cmd_v_x10=post_i16(v*10.);slow.cmd_w_x10=post_i16(DEG(w)*10.);
            slow.speed_l=post_i16(ls);slow.speed_r=post_i16(rs);
        }
        memcpy(wave.rgb,slow.rgb,sizeof wave.rgb);
        wave.enc_x2=post_i16(o->enc*2.);wave.yaw_x10=slow.yaw_x10;
        bool trigger=o->dark[0]>.22||o->dark[1]>.22||
            (o->colored[0]&&o->dark[0]>.10)||(o->colored[1]&&o->dark[1]>.10);
        post_log_sample(&post_log,slow,wave,v>0.,trigger);
    }
    return 1;
}
static double hardware_gyro_rate(void){
    float a[3]={0,0,0};
    hub_imu_get_angular_velocity(a);
    return a[2];
}
static void hardware_stage(const char *name,int x,int y,int retry){
    PostPhase phase=post_phase_id(name);
    bool peak_event=phase==PL_ACCEPT||phase==PL_RETRY_ALIGN;
    post_log_event(&post_log,phase,post_now_us(),x,y,retry,
        peak_event?post_i16(trial.r.delta_ms):0,
        peak_event?post_i16(trial.r.correction*1000.):0,post_i16(gyro_bias*100.));
    /* Do not play completion tones during any intermediate stage. */
    syslog(LOG_NOTICE,"POST %s X=%d Y=%d retry=%d",name,x,y,retry);
    if(strcmp(name,"cross_accepted")==0){
        syslog(LOG_NOTICE,"POST peak delta_ms=%d angle_mdeg=%d",
               (int)trial.r.delta_ms,(int)(trial.r.correction*1000.));
        hub_display_number((int8_t)(x+y));
    }else if(strcmp(name,"retry_align")==0){
        syslog(LOG_NOTICE,"POST retry delta_ms=%d angle_mdeg=%d",
               (int)trial.r.delta_ms,(int)(trial.r.correction*1000.));
        hub_display_char('A');
    }else if(strcmp(name,"reverse_trace")==0)hub_display_char('B');
    else if(strcmp(name,"entry_trace")==0)hub_display_char('T');
    else if(strncmp(name,"pivot",5)==0)hub_display_char('P');
}
/* Same direct USB CDC port as the front program. No writes in the control loop.
 * CSV rows remain in RAM after either a successful or failed/aborted export. */
#include "usb_export_transport.h"
/* A=all, P=normal 10 Hz, W=100 Hz waveform, E=event records.
 * Each section can be requested independently after an interrupted full export. */
static unsigned post_export_section;
static bool post_usb_printf(const char *format,...) __attribute__((format(printf,1,2)));
static bool post_usb_printf(const char *format,...){
    if(!post_csv_ok)return false;
    va_list args;va_start(args,format);
    int len=vsnprintf(post_csv_buffer,sizeof post_csv_buffer,format,args);
    va_end(args);
    if(len<0||(size_t)len>=sizeof post_csv_buffer){post_csv_ok=false;usb_export_error=USB_E_FORMAT;return false;}
    for(size_t sent=0;sent<(size_t)len;){
        size_t chunk=(size_t)len-sent;if(chunk>USB_EXPORT_CHUNK)chunk=USB_EXPORT_CHUNK;
        ER_UINT n=usb_export_write(post_csv_buffer+sent,(uint_t)chunk,cancelled);
        if(n<=0||(size_t)n>chunk){post_csv_ok=false;return false;}
        sent+=(size_t)n;
        dly_tsk(2000U);
    }
    return true;
}
static bool post_export_continue(unsigned row){
    if(row%10u==0)dly_tsk(20000U);
    if(cancelled()){usb_export_error=USB_E_CANCEL;return false;}
    return post_csv_ok;
}
static bool export_post_log(void){
    brake();
    if(!post_log.valid){usb_export_error=USB_E_NONE;syslog(LOG_NOTICE,"POST: no stored run");return false;}
    post_csv_ok=true;hub_display_char('D');
    if(!usb_export_begin(cancelled)){post_csv_ok=false;return false;}
    if(!post_usb_printf("\r\n# POST_LINE_TRACE_LR_EXPORT,1\r\n"
       "# RUN,course=%c,reason=%s,X=%d,Y=%d,retries=%d,duration_us=%lu,time_offset_us=%lu\r\n",
       last_side==1?'L':'R',last_result.reason,last_result.x,last_result.y,last_result.retries,
       (unsigned long)post_log.last_us,(unsigned long)post_log.time_offset_us))return false;
    post_usb_printf("# CALIBRATION,white_l_x10=%d,black_l_x10=%d,white_r_x10=%d,black_r_x10=%d,forward_mm=%d,spacing_mm=%d,wheel_mm=%d,track_mm=%d\r\n",
       (int)lround(last_white[0]*10.),(int)lround(last_black[0]*10.),
       (int)lround(last_white[1]*10.),(int)lround(last_black[1]*10.),
       (int)last_forward,(int)SPACING,(int)WHEEL,(int)TRACK);
    post_usb_printf("# SENSOR_MODEL,sensor_spacing_x10_mm=%d,body_x10_mm=%d/%d/%d,ref_height_mm=%d,footprint_mm=%d/%d/%d,sample_hz=%u,line_width_mm=%d\r\n",
           (int)(COLOR_SENSOR_SPACING_MM*10), COLOR_SENSOR_BODY_X10_MM,
           COLOR_SENSOR_BODY_Y10_MM, COLOR_SENSOR_BODY_Z10_MM,
           COLOR_SENSOR_REFERENCE_HEIGHT_MM, COLOR_SENSOR_FOOTPRINT_MIN_MM,
           COLOR_SENSOR_FOOTPRINT_NOMINAL_MM, COLOR_SENSOR_FOOTPRINT_MAX_MM,
           COLOR_SENSOR_SAMPLE_HZ, COLOR_LINE_WIDTH_MM);
    post_usb_printf("# STRATEGY,post_v9=steady-wheel70-otherwise25,read_offset=api_midpoint,usb_chunk_bytes=32,usb_worker=1,usb_drain=1\r\n");
    post_usb_printf("# STORAGE,slow_hz=10,slow_total=%lu,slow_stored=%lu,slow_overwritten=%lu,wave_target_hz=100,wave_stored=%lu,wave_dropped=%lu,wave_max_gap_us=%lu,wave_gaps_gt_15ms=%lu,event_stored=%lu,event_dropped=%lu\r\n",
       (unsigned long)post_log.slow_total,(unsigned long)post_log.slow_count,
       (unsigned long)(post_log.slow_total-post_log.slow_count),(unsigned long)post_log.wave_count,
       (unsigned long)post_log.wave_dropped,(unsigned long)post_log.wave_max_gap_us,
       (unsigned long)post_log.wave_gap_count,(unsigned long)post_log.event_count,(unsigned long)post_log.event_dropped);
    if(post_export_section==0 || post_export_section==1){
    post_usb_printf("POST_DATA_BEGIN\r\n"
      "time_us,phase,scan_id,x,y,retry,rgb_left_r,rgb_left_g,rgb_left_b,rgb_right_r,rgb_right_g,rgb_right_b,left_count_deg,right_count_deg,yaw_deg_x10,gyro_z_dps_x10,gyro_bias_dps_x100,cmd_v_mm_s_x10,cmd_w_deg_s_x10,left_speed_dps,right_speed_dps\r\n");
    for(uint32_t i=0;i<post_log.slow_count;i++){
        if(!post_export_continue(i))goto interrupted;
        const PostSlowRecord *r=post_log_slow_at(&post_log,i);
        post_usb_printf("%lu,%s,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
          (unsigned long)r->t_us,post_phase_names[r->phase],r->scan_id,r->x,r->y,r->retry,
          r->rgb[0][0],r->rgb[0][1],r->rgb[0][2],r->rgb[1][0],r->rgb[1][1],r->rgb[1][2],
          r->count_l,r->count_r,r->yaw_x10,r->gyro_x10,r->bias_x100,r->cmd_v_x10,r->cmd_w_x10,r->speed_l,r->speed_r);
    }
    post_usb_printf("POST_DATA_END\r\n");
    }
    if(post_export_section==0 || post_export_section==2){
    post_usb_printf("POST_WAVE_BEGIN\r\n"
      "time_us,scan_id,rgb_left_r,rgb_left_g,rgb_left_b,rgb_right_r,rgb_right_g,rgb_right_b,encoder_mm_x2,yaw_deg_x10,left_read_offset_us,right_read_offset_us\r\n");
    for(uint32_t i=0;i<post_log.wave_count;i++){
        if(!post_export_continue(i))goto interrupted;
        const PostWaveRecord *r=&post_log.wave[i];
        post_usb_printf("%lu,%u,%u,%u,%u,%u,%u,%u,%d,%d,%u,%u\r\n",
          (unsigned long)r->t_us,r->scan_id,r->rgb[0][0],r->rgb[0][1],r->rgb[0][2],
          r->rgb[1][0],r->rgb[1][1],r->rgb[1][2],r->enc_x2,r->yaw_x10,r->left_offset_us,r->right_offset_us);
    }
    post_usb_printf("POST_WAVE_END\r\n");
    }
    if(post_export_section==0 || post_export_section==3){
    post_usb_printf("POST_EVENTS_BEGIN\r\n"
      "time_us,phase,scan_id,x,y,retry,delta_ms,angle_mdeg,gyro_bias_dps_x100\r\n");
    for(uint32_t i=0;i<post_log.event_count;i++){
        if(!post_export_continue(i))goto interrupted;
        const PostEventRecord *r=&post_log.events[i];
        post_usb_printf("%lu,%s,%u,%u,%u,%u,%d,%d,%d\r\n",
          (unsigned long)r->t_us,post_phase_names[r->phase],r->scan_id,r->x,r->y,r->retry,
          r->delta_ms,r->angle_mdeg,r->bias_x100);
    }
    post_usb_printf("POST_EVENTS_END\r\n");
    }
    return post_usb_printf("POST_EXPORT_END\r\n") && usb_export_drain(cancelled);
interrupted:
    if(post_csv_ok)post_usb_printf("\r\n# POST_EXPORT_ABORTED\r\n");
    return false;
}

static void geometry_menu(void){
    release_buttons();
    while(true){
        hub_display_number((int8_t)forward_mm);
        uint32_t b=buttons();
        if(b&HUB_BUTTON_CENTER){release_buttons();return;}
        if(b&HUB_BUTTON_LEFT){forward_mm=clip(forward_mm-5,35,95);release_buttons();}
        if(b&HUB_BUTTON_RIGHT){forward_mm=clip(forward_mm+5,35,95);release_buttons();}
        dly_tsk(30000U);
    }
}
static void report_error(void){
    brake();hub_display_char('E');hub_speaker_play_tone(220,250);
}
void main_task(intptr_t exinf){
    (void)exinf;
    ml=pup_motor_get_device(PBIO_PORT_ID_E);mr=pup_motor_get_device(PBIO_PORT_ID_A);
    cs[0]=pup_color_sensor_get_device(PBIO_PORT_ID_B);cs[1]=pup_color_sensor_get_device(PBIO_PORT_ID_D);
    force=pup_force_sensor_get_device(PBIO_PORT_ID_C);
    hub_speaker_set_volume(5);
    if(!ml||!mr||!cs[0]||!cs[1]||!force||
       pup_motor_setup(ml,PUP_DIRECTION_COUNTERCLOCKWISE,true)!=PBIO_SUCCESS||
       pup_motor_setup(mr,PUP_DIRECTION_CLOCKWISE,true)!=PBIO_SUCCESS||
       hub_imu_init()!=PBIO_SUCCESS){
        report_error();ext_tsk();return;
    }
    brake();
    const char menu[]={'L','R','C','S','D'};int selection=0;
    for(;;){
        hub_display_char(menu[selection]);uint32_t b=buttons();
        if(b&HUB_BUTTON_LEFT){selection=(selection+4)%5;release_buttons();}
        else if(b&HUB_BUTTON_RIGHT){selection=(selection+1)%5;release_buttons();}
        else if(b&HUB_BUTTON_CENTER){
            release_buttons();
            if(selection==4){
                const char sections[]={'A','P','W','E'};
                bool export_confirmed=false;
                for(;;){
                    hub_display_char(sections[post_export_section]);
                    uint32_t key=buttons();
                    if(key&HUB_BUTTON_CENTER){export_confirmed=true;release_buttons();break;}
                    if(key&HUB_BUTTON_LEFT){post_export_section=(post_export_section+3)%4;release_buttons();}
                    else if(key&HUB_BUTTON_RIGHT){post_export_section=(post_export_section+1)%4;release_buttons();}
                    if(pup_force_sensor_touched(force))break;
                    dly_tsk(20000U);
                }
                if(!export_confirmed)continue;
                bool ok=export_post_log();
                hub_display_char(ok?'O':'E');dly_tsk(700000U);
                if(!ok){hub_display_number((int8_t)usb_export_error);dly_tsk(1200000U);}
                release_buttons();continue;
            }
            if(selection==3){geometry_menu();continue;}
            if(selection==2){
                if(calibrate_colors()){hub_display_char('O');hub_speaker_play_tone(660,120);}
                else report_error();
                dly_tsk(700000U);continue;
            }
            /* Confirm route first, place at the appropriate final-line edge,
             * press/release C and leave the robot still for gyro calibration. */
            hub_display_char(menu[selection]);
            if(!force_start()){release_buttons();continue;}
            if(!calibrate_gyro()){report_error();dly_tsk(700000U);continue;}
            /* Clear only when a new run really starts, not on menu/export. */
            last_side=selection==0?1:-1;last_forward=forward_mm;
            memcpy(last_white,white,sizeof white);memcpy(last_black,black,sizeof black);
            post_log_start(&post_log,0);
            Result r;
            bool ok=post_trace_run(selection==0?1:-1,forward_mm,hardware_sample,hardware_stage,hardware_gyro_rate,&gyro_bias,&r);
            brake();last_result=r;post_log_finish(&post_log);
            if(ok&&r.x==4&&r.y==3){
                hub_display_char('O');hub_speaker_play_tone(880,180);dly_tsk(240000U);
                hub_speaker_play_tone(1175,250);
            }else{
                syslog(LOG_ERROR,"POST stopped: %s X=%d Y=%d",r.reason,r.x,r.y);
                report_error();
            }
            /* No automatic restart. Next trial requires a new menu confirm and C press. */
            dly_tsk(900000U);release_buttons();
        }
        dly_tsk(20000U);
    }
}
#endif
