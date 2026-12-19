/* Host-only copy of the existing reverse trace with a smaller optical
 * outer-edge offset (5 mm instead of 10 mm) to leave more body clearance
 * for the 90-degree turn. No map truth or pose is used. */
static bool inward_trace(Trial *c,bool reverse){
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
