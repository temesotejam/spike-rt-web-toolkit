"""V9 post-grid candidate: bounded waveform centre estimate, damped re-alignment.
Only measured RGB, timestamps and wheel counts. Original pulse/color/width,
0.7 deg acceptance, 4+3 counts, clearance and time budgets are unchanged."""
VARIANTS=("post-v9-mid","post-v9-damped","post-v9-efficient","post-v9-efficient-only","post-v9-lean","post-v9-lean70","post-v9-wheel50","post-v9-wheel70")
def patch_post(s,name):
    assert name in VARIANTS
    def edit(a,b):
        nonlocal s
        assert s.count(a)==1,(name,a,s.count(a))
        s=s.replace(a,b)
    if name in ("post-v9-mid","post-v9-damped","post-v9-efficient"):
        # Preserve all original validity checks (peak) before alternate estimate.
        a='static bool robust_peak(Trial *c,Pulse *p,double *position,double *time){'
        edit(a,'''/* Crossing centre at several relative thresholds. Broad symmetric
 * response is less sensitive to a noisy apex or absolute gain difference.
 * Use only complete paired threshold crossings and reject inconsistent
 * centres; fall back to original quadrature estimate on irregular shapes. */
static bool crossing_midpoints(Pulse *p,double *position,double *time){
    if(p->n<12)return false;
    static double smooth[N_PULSE];
    double lo=p->base,hi=-1.;int top=0;
    for(int i=0;i<p->n;i++){
        double sum=0;int n=0;
        for(int j=i-2;j<=i+2;j++)if(j>=0&&j<p->n){sum+=p->data[j].d;n++;}
        smooth[i]=sum/n;
        if(smooth[i]>hi){hi=smooth[i];top=i;}
    }
    if(hi-lo<.40||top<4||top>=p->n-4)return false;
    double pos[5],tm[5];int n=0;
    for(int k=0;k<5;k++){
        double h=lo+(.34+.09*k)*(hi-lo);int u=-1,v=-1;
        for(int i=top;i>yZERO;i--)if(smooth[i-1]<h&&smooth[i]>=h){u=i;break;}
        for(int i=top+1;i<p->n;i++)if(smooth[i-1]>=h&&smooth[i]<h){v=i;break;}
        if(u<=0||v<=u||v>=p->n||smooth[u]==smooth[u-1]||smooth[v]==smooth[v-1])continue;
        double a=clip((h-smooth[u-1])/(smooth[u]-smooth[u-1]),0,1);
        double b=clip((h-smooth[v-1])/(smooth[v]-smooth[v-1]),0,1);
        Sample l=p->data[u-1],ll=p->data[u],r=p->data[v-1],rr=p->data[v];
        double ls=l.s+a*(ll.s-l.s),rs=r.s+b*(rr.s-r.s);
        double lt=l.t+a*(ll.t-l.t),rt=r.t+b*(rr.t-r.t);
        if(rs-ls<7||rs-ls>40||rt<=lt)continue;
        pos[n]=.5*(ls+rs);tm[n]=.5*(lt+rt);n++;
    }
    if(n<3)return false;
    double sp=0,st=0,minp=pos[0],maxp=pos[0],mint=tm[0],maxt=tm[0];
    for(int i=0;i<n;i++){sp+=pos[i];st+=tm[i];minp=fmin(minp,pos[i]);maxp=fmax(maxp,pos[i]);mint=fmin(mint,tm[i]);maxt=fmax(maxt,tm[i]);}
    if(maxp-minp>1.5||maxt-mint>.06)return false;
    *position=sp/n;*time=st/n;return true;
}
'''.replace('yZERO','0')+a)
        edit('    *position=pos/n;*time=tm/n;return true;\n}', '''    *position=pos/n;*time=tm/n;
    double mp,mt;
    if(crossing_midpoints(p,&mp,&mt)&&fabs(mp-*position)<1.50&&fabs(mt-*time)<.065){
        *position=.30*(*position)+.70*mp;
        *time=.30*(*time)+.70*mt;
    }
    return true;
}''')
    if name in ("post-v9-damped","post-v9-efficient"):
        edit('    for(int attempt=0;attempt<5;attempt++){','    double previous_angle=0;\n    for(int attempt=0;attempt<5;attempt++){')
        edit('        double target=measure_yaw+angle;','''        double gain=1.;
        if(fabs(angle)<RAD(3.0))gain=(attempt>0&&angle*previous_angle<0)?.62:.85;
        double target=measure_yaw+gain*angle;
        previous_angle=angle;''')
    if name in ("post-v9-efficient","post-v9-efficient-only","post-v9-lean","post-v9-lean70"):
        # Already stopped and bias refreshed at scan start. Keep the post-back
        # stationary recalibration and the next scan's recalibration.
        edit('if(!refresh_bias(c)||!move(c,-back,"retry_back")||!refresh_bias(c))return false;',
             'if(!move(c,-back,"retry_back")||!refresh_bias(c))return false;')
    if name in ("post-v9-lean","post-v9-lean70"):
        # Keep first scan and post-reverse calibration. For a local small
        # remeasure the post-reverse bias is recent; brake but avoid duplicate.
        edit("""        if(!refresh_bias(c))return false;
        const double ref=c->o.yaw,start=c->o.enc,time=c->o.t;""", """        if(attempt==0){if(!refresh_bias(c))return false;}
        else if(!stop(c))return false;
        const double ref=c->o.yaw,start=c->o.enc,time=c->o.t;""")
        edit('const double gate=(attempt||local)?16.:initial_gate;', 'const double gate=attempt?12.:(local?16.:initial_gate);')
        edit('fabs(angle)<RAD(6.)?36.:44.', 'fabs(angle)<RAD(6.)?32.:44.')
        if name=="post-v9-lean70":
            edit(')?24.:60.0;', ')?24.:70.0;')
            edit('initial_gate+38.', 'initial_gate+20.')
    if name in ("post-v9-wheel50","post-v9-wheel70"):
        weight=".50" if name.endswith("50") else ".70"
        edit('if(fabs(gy-en)<8.)rate=.75*gy+.25*en;',
             """if(fabs(gy-en)<8.){
        /* Rolling odometry is more reliable during steady common-mode
           traverse than during a pivot/slip. Preserve gyro fallback. */
        double w=(vl*vr>0&&fmin(fabs(vl),fabs(vr))>12.&&fabs(vl-vr)<15.)?WEIGHT:.25;
        rate=(1.-w)*gy+w*en;
    }""".replace("WEIGHT",weight))
    return s
