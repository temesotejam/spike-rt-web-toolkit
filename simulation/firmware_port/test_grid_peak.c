/* Synthetic waveform regression for the actual firmware peak estimator.
 * No field geometry or true pose enters the estimator itself. */
#define POST_TRACE_HOST
#include "Post_Line_Trace_LR.c"
#include <stdio.h>
#include <assert.h>

static unsigned rng;
static double noise(void){
    rng=1664525u*rng+1013904223u;
    return ((double)(rng>>8)/16777215.-.5)*.03;
}
static double response(double x,double sigma){
    return .5*(erf((10.-x)/(sqrt(2.)*sigma))-
               erf((-10.-x)/(sqrt(2.)*sigma)));
}
static double angle_error(bool legacy,double *worst){
    double sse=0;
    unsigned n=0;
    *worst=0;
    for(int width=12;width<=16;width+=2){
      for(int run=0;run<60;run++){
        static Trial c;
        memset(&c,0,sizeof c);
        rng=1u+(unsigned)run*17u+(unsigned)width*7919u;
        double delta=(run%9-4)*.22;
        double held[2]={0},last[2]={-1.,-1.};
        double period[2]={.009,.013};
        double delay[2]={.005,.007};
        double offset=(run%13)*.017;
        for(int i=0;i<230;i++){
            const double t=.01*i,s=-27.+24.*t;
            c.o.t=t;c.o.enc=round((s+offset)/.384)*.384-offset;
            for(int j=0;j<2;j++){
                if(t-last[j]+1e-8>=period[j]){
                    last[j]=t;
                    held[j]=response(s-24.*delay[j]-(j?delta/2:-delta/2),width/4.)+noise();
                }
                c.o.dark[j]=held[j]; c.o.colored[j]=0;
                assert(observe_pulse(&c,&c.pulse[j],j,s+27.,0));
            }
        }
        double p[2],tm[2];
        for(int j=0;j<2;j++){
            assert(c.pulse[j].state==2);
            if(!legacy){assert(robust_peak(&c,&c.pulse[j],&p[j],&tm[j]));continue;}
            // Historical three-level first/last threshold interpolation.
            Pulse *q=&c.pulse[j];double lo=1e9,hi=-1e9;
            for(int i=0;i<q->n;i++){lo=fmin(lo,q->data[i].d);hi=fmax(hi,q->data[i].d);}
            double pos=0;int count=0;
            for(int k=0;k<3;k++){
                double h=lo+(.46+.11*k)*(hi-lo);int a=-1,b=-1;
                for(int i=1;i<q->n;i++){
                    if(q->data[i-1].d<h&&q->data[i].d>=h&&a<0)a=i;
                    if(q->data[i-1].d>=h&&q->data[i].d<h)b=i;
                }
                if(a<1||b<=a)continue;
                Sample u=q->data[a-1],v=q->data[a],w=q->data[b-1],z=q->data[b];
                double f=(h-u.d)/(v.d-u.d),g=(h-w.d)/(z.d-w.d);
                pos+=.5*(u.s+f*(v.s-u.s)+w.s+g*(z.s-w.s));count++;
            }
            assert(count>=2);p[j]=pos/count;
        }
        // Physical peak delta, without correcting unknown delay, so error
        // includes both quantization and asynchronous sample/hold.
        double err=DEG(atan((p[1]-p[0])/SPACING)-atan(delta/SPACING));
        *worst=fmax(*worst,fabs(err));sse+=err*err;n++;
      }
    }
    return sqrt(sse/n);
}
int main(void){
    double oldmax,newmax;
    double old=angle_error(true,&oldmax),now=angle_error(false,&newmax);
    printf("angle RMSE old=%.4f deg new=%.4f deg; max old=%.4f new=%.4f\n",old,now,oldmax,newmax);
    // Preserve validation against colored/weak/overwide waveforms.
    static Trial c;
    Pulse p={0};p.n=30;
    for(int i=0;i<p.n;i++){p.data[i]=(Sample){.01*i,i*1.0,(i>5&&i<24)?1.:0.,0};}
    double pos,t;
    assert(robust_peak(&c,&p,&pos,&t));
    p.data[15].color=1;c.r.reason=NULL;assert(!robust_peak(&c,&p,&pos,&t));assert(!strcmp(c.r.reason,"colored_crossing"));
    for(int i=0;i<p.n;i++){p.data[i].color=0;p.data[i].d*=.2;}
    c.r.reason=NULL;assert(!robust_peak(&c,&p,&pos,&t));assert(!strcmp(c.r.reason,"weak_pulse"));
    for(int i=0;i<p.n;i++){p.data[i].s=i*3.;p.data[i].d=(i>5&&i<24)?1.:0.;}
    c.r.reason=NULL;assert(!robust_peak(&c,&p,&pos,&t));assert(!strcmp(c.r.reason,"pulse_width"));
    puts("color, strength and width rejection preserved");
    assert(now<old);
}
