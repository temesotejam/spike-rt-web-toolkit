/* Host-only candidate v5/v6: slow only near the expected line, estimate the
 * waveform centre from both flanks, and re-estimate stationary gyro bias.
 * All quantities here come from the actual controller observations.
 * The original acceptance bound (0.7 deg) is unchanged. */
static bool refresh_bias(Trial *c);
static bool robust_peak(Trial *c,Pulse *p,double *position,double *time){
    double dummy_pos,dummy_time;
    if(!peak(c,p,&dummy_pos,&dummy_time))return false; // original color/width/strength gates
    double lo=1e9,hi=-1e9;
    for(int i=0;i<p->n;i++){lo=fmin(lo,p->data[i].d);hi=fmax(hi,p->data[i].d);}
    double pos=0,tm=0;int n=0;
    // At multiple normalized heights use entry/exit edges, interpolated in
    // encoder-distance and sample time. Averaging guards a noisy single apex.
    for(int k=0;k<3;k++){
        double h=lo+(.46+.11*k)*(hi-lo);
        int a=-1,b=-1;
        for(int i=1;i<p->n;i++){
            if(p->data[i-1].d<h&&p->data[i].d>=h&&a<0)a=i;
            if(p->data[i-1].d>=h&&p->data[i].d<h)b=i;
        }
        if(a<1||b<=a)continue;
        Sample u=p->data[a-1],v=p->data[a],w=p->data[b-1],z=p->data[b];
        double f=(h-u.d)/(v.d-u.d),g=(h-w.d)/(z.d-w.d);
        pos+=.5*(u.s+f*(v.s-u.s)+w.s+g*(z.s-w.s));
        tm+=.5*(u.t+f*(v.t-u.t)+w.t+g*(z.t-w.t));n++;
    }
    if(n<2){*position=dummy_pos;*time=dummy_time;return true;}
    *position=pos/n;*time=tm/n;return true;
}
/* Motion controller deliberately decelerates before line detection.
 * 40/55 mm/s on open floor; 24 mm/s through the stripe. Retry from ~40 mm
 * ahead of line, at the SAME measurement speed, not creeping indefinitely. */
static bool robust_window_v5(Trial *c,bool axis_x,int num,bool local,double initial_gate){
    double budget=local?180.:(num==1?(axis_x?600.:315.):390.);
    for(int attempt=0;attempt<5;attempt++){
        stage(c,axis_x?(local?"x_remeasure":"x_measure"):"y_measure",attempt);
        if(!refresh_bias(c))return false;
        const double ref=c->o.yaw,start=c->o.enc,time=c->o.t;
        memset(c->pulse,0,sizeof(c->pulse));
        for(int j=0;j<2;j++)c->pulse[j].base=c->o.dark[j];
        bool seen=false;int color_ticks=0;
        double hist_t[2200],hist_yaw[2200];int hist_n=0;
        entry_bad_anchor=INFINITY;
        const double gate=(attempt||local)?16.:initial_gate;
        // Pitch and distance gate derived from observed previous line, not
        // absolute map coordinates. Slow only in approximate measurement zone.
        double slow_at=(attempt||local)?0.:(num==1?(axis_x?initial_gate+125.:fmax(0.,initial_gate+38.)):215.);
        for(int k=0;k<2200;k++){
            double progress=c->o.enc-start;
            double speed=(progress>=slow_at||c->pulse[0].state||c->pulse[1].state)?24.:(post_policy>=6?55.:GRID_SPEED);
            if(!step(c,speed,clip(6.0*(ref-c->o.yaw),-RAD(30),RAD(30))))return false;
            progress=c->o.enc-start;
            hist_t[hist_n]=c->o.t;hist_yaw[hist_n++]=c->o.yaw;
            for(int j=0;j<2;j++)if(!observe_pulse(c,&c->pulse[j],j,progress,gate))return false;
            double first=INFINITY;
            for(int j=0;j<2;j++)if(c->pulse[j].n>=2)first=fmin(first,c->pulse[j].data[0].s);
            if(isfinite(first)&&c->o.enc-first>55.){entry_bad_anchor=first;return fail(c,"pulse_too_long");}
            bool color=false;
            if(progress>=gate)for(int j=0;j<2;j++)
                if(c->o.colored[j]&&c->o.dark[j]-c->pulse[j].base>.16)color=true;
            if(axis_x&&(num==1||post_policy>=7)&&color){
                if(++color_ticks>=3){entry_bad_anchor=fmin(first,c->o.enc);return fail(c,"colored_crossing");}
            }else color_ticks=0;
            if(fabs(c->o.yaw-ref)>RAD(4))return fail(c,"heading_changed");
            if(c->pulse[0].state==2&&c->pulse[1].state==2){seen=true;break;}
            if(progress>budget||c->o.t-time>(local?12:22))break;
        }
        if(!seen)return fail(c,"line_not_seen");
        double a,b,ta,tb;
        if(!robust_peak(c,&c->pulse[0],&a,&ta)||!robust_peak(c,&c->pulse[1],&b,&tb))return false;
        double centre=(a+b)/2,angle=atan((b-a)/SPACING);
        double midtime=(ta+tb)/2,measure_yaw=c->o.yaw;
        for(int i=1;i<hist_n;i++)if(hist_t[i]>=midtime){
            double f=clip((midtime-hist_t[i-1])/(hist_t[i]-hist_t[i-1]),0,1);
            measure_yaw=hist_yaw[i-1]+f*(hist_yaw[i]-hist_yaw[i-1]);break;
        }
        double target=measure_yaw+angle;
        if(!stop(c))return false;
        c->r.correction=DEG(angle);c->r.delta_ms=(tb-ta)*1000;
        fprintf(stderr,"INTEGRATED v5/v6 scan axis=%c num=%d attempt=%d angle=%.3f delta_ms=%.2f\n",axis_x?'x':'y',num,attempt,DEG(angle),c->r.delta_ms);
        if(fabs(angle)>RAD(22))return fail(c,"angle_unreliable");
        if(fabs(angle)<=RAD(.7)){
            c->last_anchor=centre;if(axis_x)c->r.x++;else c->r.y++;
            stage(c,"cross_accepted",attempt);return true;
        }
        if(attempt==4)break;
        c->r.retries++;
        double back=c->o.enc-centre+44.;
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

static bool robust_window(Trial *c,bool axis_x,int num,bool local,double gate){
    return post_policy==4?robust_window_v4(c,axis_x,num,local,gate):robust_window_v5(c,axis_x,num,local,gate);
}
