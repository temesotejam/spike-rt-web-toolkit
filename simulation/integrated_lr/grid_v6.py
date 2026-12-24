"""Temporary post C candidates using only available sensors and clock.
A near-black RGB sample can have high *relative* saturation due to a small
offset. Require both relative and absolute chroma for a color classification.
The original waveform width, minimum contrast, 0.7-degree agreement and
four-plus-three line counts remain unchanged.
"""
from stability_candidate import replace, patch_post as v5_post

VARIANTS={
    'post-v6-color':(30,30,False),
    'post-v6-color45':(45,30,False),
    'post-v6-bias':(30,75,False),
    'post-v6-timed':(30,75,True),
    'post-v6-timed-short':(30,45,True),
    'post-v6-fused10':(30,45,True),
    'post-v6-fused25':(30,45,True),
    'post-v6-damped':(30,45,True),
}
def flags(variant):
    chroma,n,timed=VARIANTS[variant]
    base=['-DSIM_STABLE_TANGENT=1',f'-DSIM_GRID_CHROMA={chroma}']+(['-DSIM_GRID_TIMED=1'] if timed else [])
    if 'fused' in variant:base+=[f'-DSIM_GRID_FUSION={0.10 if variant.endswith("10") else 0.25}']
    return base

def patch_post(source,variant):
    chroma,n,timed=VARIANTS[variant]
    source=v5_post(source,'post-n')
    if n!=30:
        source=replace(source,'    for(int k=0;k<100;k++){','    for(int k=0;k<200;k++){')
        source=replace(source,'        if(n>=30)break;',f'        if(n>={n})break;')
        source=replace(source,'    if(n<30)return fail(c,"stationary_bias_unavailable");',f'    if(n<{n})return fail(c,"stationary_bias_unavailable");')
    if not timed:return source
    source=replace(source,'    int red[2], colored[2];','    int red[2], colored[2];\n    double sample_t[2];')
    source=replace(source,'    Observation *o=&c->o; double d=o->dark[j];int color=o->colored[j];','''    Observation *o=&c->o; double d=o->dark[j];int color=o->colored[j];
    double sample_t=o->sample_t[j];
    double sample_s=o->enc+.5*(o->vl+o->vr)*(sample_t-o->t);''')
    # Only the pulse stores controller-side sample timestamps. No true sensor
    # update/delivery timestamp is supplied (it is hidden in the real plant).
    source=source.replace('pulse_add(c,p,o->t,o->enc,','pulse_add(c,p,sample_t,sample_s,')
    anchor='        double centre=(a+b)/2,angle=atan((b-a)/SPACING);'
    source=replace(source,anchor,'''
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
'''+anchor)
    if variant=='post-v6-damped':
        source=replace(source,"    for(int attempt=0;attempt<5;attempt++){",
            "    double last_angle=0;\n    for(int attempt=0;attempt<5;attempt++){")
        source=replace(source,"        double target=measure_yaw+angle;",
            """        double gain=1.;
        if(fabs(angle)<RAD(3.0))gain=(attempt>0 && angle*last_angle<0)?.55:.80;
        double target=measure_yaw+gain*angle;
        last_angle=angle;""")
    return source
