"""Closed-loop prototype for post-line-trace, NOT firmware or real-world validation.
Course model uses known map geometry. Controller receives only simulated sensors,
wheel encoder distances, an IMU heading and nominal geometry/parameters.
Truth is used only for plant integration, generated observations and score.
"""
from __future__ import annotations
import argparse, csv, json, math, random, statistics
from collections import Counter
from dataclasses import dataclass, asdict, replace
from pathlib import Path

HERE=Path(__file__).resolve().parent
COURSE_PATH=next((p for ancestor in HERE.parents for p in (ancestor/'docs'/'post-line-trace-course.json',ancestor/'post-line-trace-course.json') if p.exists()),None)
if COURSE_PATH is None:raise FileNotFoundError('post-line-trace-course.json')
COURSE=json.loads(COURSE_PATH.read_text())
CAL=json.loads((HERE/'calibrated_sensor_profiles.json').read_text())['profiles']
S=COURSE['coordinate_system']['nominal_mm_per_px']
PITCH=65*S; TRACK=144.; F=35.; HALF=12.; RED_R=37.5; LINE_HALF=10.
DT=.01
def clamp(x,a,b):return min(b,max(a,x))
def wrap(x):return math.atan2(math.sin(x),math.cos(x))
def rad(x):return math.radians(x)
def deg(x):return math.degrees(x)
def gauss_edge(x,s):return .5*(1+math.erf(x/(math.sqrt(2)*s)))
def strip(d,s):return gauss_edge(LINE_HALF-d,s)-gauss_edge(-LINE_HALF-d,s)
def optical(d,s=3.5,halo=.2):
    n=(1+halo)*strip(0,s)-halo*strip(0,2.4*s)
    return ((1+halo)*strip(d,s)-halo*strip(d,2.4*s))/n

@dataclass
class Case:
    name:str='nominal'
    profile:str='default_824_721'
    start_lateral:float=0.
    start_heading:float=0.
    white_shift:float=0.
    diff_shift:float=0.
    gain:float=1.
    noise:float=.25
    wheel_l:float=1.
    wheel_r:float=1.
    track_scale:float=1.
    gyro_drift:float=0.
    gyro_noise:float=.06
    tau:float=.110773
    sigma:float=3.5
    sensor_lag:float=.015
    slip:float=0.
    seed:int=1
    sensor_forward:float=35.

class Field:
    def __init__(self,route,sensor_forward=F):
        self.front=max(63.,sensor_forward+15.);self.route=route;self.side=1 if route=='L' else -1
        c=COURSE['courses'][route];rx,ry=c['red_goal_px'];self.rx,self.ry=rx,ry
        self.xs=sorted((x-rx)*S for x in c['grid_x_px'])
        self.ys=sorted((ry-y)*S for y in c['grid_y_px'])
        self.goal=((c['bonus_cell']['center_px'][0]-rx)*S,(ry-c['bonus_cell']['center_px'][1])*S)
        self.goal_bounds=(self.goal[0]-PITCH/2,self.goal[0]+PITCH/2,self.goal[1]-PITCH/2,self.goal[1]+PITCH/2)
        self.markers=[((x-rx)*S,(ry-y)*S,c['grid_colors_top_to_bottom'][i][j])
                      for i,y in enumerate(c['grid_y_px']) for j,x in enumerate(c['grid_x_px'])]
    def raster_distance(self,x,y):
        # Segment distance for vertical final trace + seven actual grid segments.
        d=math.hypot(x,max(0.,y+RED_R)) # endpoint of black approach near red circle
        if self.ys[0]-55<y<self.ys[-1]+55 and self.xs[0]-55<x<self.xs[-1]+55:
            for xx in self.xs:d=min(d,math.hypot(x-xx,max(self.ys[0]-y,0.,y-self.ys[-1])))
            for yy in self.ys:d=min(d,math.hypot(y-yy,max(self.xs[0]-x,0.,x-self.xs[-1])))
        return d
    def surface(self,x,y,sigma):
        d=self.raster_distance(x,y); black=optical(d,sigma)
        # Provisional chromatic fraction models only; no measured red/other spectral sweep.
        red=gauss_edge(RED_R-math.hypot(x,y),sigma)
        chroma='red' if red>.5 else None
        if self.ys[0]-45<y<self.ys[-1]+45 and self.xs[0]-45<x<self.xs[-1]+45:
            for xx,yy,col in self.markers:
                if abs(x-xx)<42 and abs(y-yy)<42 and math.hypot(x-xx,y-yy)<27:
                    chroma=col; break
        if red>.02:black*=1-red
        return black,red,chroma
    def inside_floor(self,x,y):
        # Approximate white-area boundary from confirmed overview. Local crop continues
        # down the approach. x is converted to inward coordinate for mirroring.
        u=self.side*x
        if u<-(30 if self.route=='L' else 30)*S or u>361*S or y>(235-18)*S:return False
        if u>=30*S and y<-(280-235)*S:return False
        return True
    def footprint(self,x,y,th):
        # Provisional rectangular body and two wheel boxes; dimensions from concept
        # except 144-mm track and 88-mm wheels from user. Tires use width 24 mm.
        co,si=math.cos(th),math.sin(th)
        return [(x+f*co-l*si,y+f*si+l*co) for A,B,C,D in
                [(-68,self.front,-56,56),(-44,44,-84,-60),(-44,44,60,84)]
                for f in (A,B) for l in (C,D)]
    def goal_result(self,x,y,th):
        points=self.footprint(x,y,th);a,b,c,d=self.goal_bounds
        margin=min(min(px-a,b-px,py-c,d-py) for px,py in points)
        return margin,math.hypot(x-self.goal[0],y-self.goal[1])

@dataclass
class Obs:
    t:float; enc:float; gyro:float; bl:float; br:float; red_l:bool; red_r:bool; col_l:object; col_r:object
    vl:float; vr:float

class Plant:
    def __init__(self,field,case,log=False):
        self.field,self.case=field,case;self.rng=random.Random(case.seed)
        self.x=-field.side*(HALF+9.5)+case.start_lateral
        self.y=-260.;self.th=math.pi/2+rad(case.start_heading)
        self.initial_th=self.th;self.t=0.;self.wl=self.wr=self.enc_l=self.enc_r=0.
        self.log=[] if log else None;self.phase='entry';self.counts=(0,0)
        self.outside=False;self.first_outside=None
        self.last_raw=[0.,0.];self.last_red=[0.,0.];self.first=True
        self.obs=self.sense()
    def sense(self):
        z=[];rr=[];col=[]
        for i,lat in enumerate((HALF,-HALF)):
            x=self.x+self.case.sensor_forward*math.cos(self.th)-lat*math.sin(self.th)
            y=self.y+self.case.sensor_forward*math.sin(self.th)+lat*math.cos(self.th)
            dark,r,c=self.field.surface(x,y,self.case.sigma)
            vals=CAL[self.case.profile]['B' if i==0 else 'D'];white,black=vals['white'],vals['black']
            raw=(white-(white-black)*dark)*self.case.gain+self.case.white_shift+(1 if i==0 else -1)*self.case.diff_shift
            raw+=self.rng.gauss(0,self.case.noise)
            raw=clamp(raw,0,100)
            a=1. if self.first or self.case.sensor_lag<=0 else 1-math.exp(-DT/self.case.sensor_lag)
            self.last_raw[i]+=a*(raw-self.last_raw[i])
            self.last_red[i]+=a*(r-self.last_red[i])
            z.append((white-self.last_raw[i])/(white-black))
            rr.append(self.last_red[i]>.49 and c=='red')
            # Red goal is armed only on the approach, not in grid.
            col.append(c)
        self.first=False
        gyro=math.pi/2+self.th-self.initial_th+rad(self.case.gyro_drift*self.t+self.rng.gauss(0,self.case.gyro_noise))
        return Obs(self.t,(self.enc_l+self.enc_r)/2,gyro,*z,*rr,*col,self.wl,self.wr)
    def step(self,v,w):
        c=self.case;vl=v-TRACK*w/2;vr=v+TRACK*w/2
        # saturation + response lag, encoder-derived wheel motion separate from true motion
        vl,vr=clamp(vl,-250,250),clamp(vr,-250,250)
        a=1-math.exp(-DT/c.tau);ol,orr=self.wl,self.wr
        self.wl+=a*(vl-self.wl);self.wr+=a*(vr-self.wr)
        el=(self.wl+ol)*.5*DT;er=(self.wr+orr)*.5*DT
        self.enc_l+=el;self.enc_r+=er
        slip=c.slip if 11.0<=self.t<11.5 else 0.
        dl=el*c.wheel_l*(1-slip);dr=er*c.wheel_r
        dh=(dr-dl)/(TRACK*c.track_scale);ds=(dl+dr)/2
        self.x+=ds*math.cos(self.th+dh*.5);self.y+=ds*math.sin(self.th+dh*.5);self.th+=dh
        self.t+=DT
        self.obs=self.sense()
        if int(round(self.t/DT))%5==0:
            if not all(self.field.inside_floor(x,y) for x,y in self.field.footprint(self.x,self.y,self.th)):
                if not self.outside:self.first_outside={'t':round(self.t,3),'phase':self.phase,'x':self.x,'y':self.y,'heading_deg':deg(self.th)}
                self.outside=True
            if self.log is not None:self.log.append(dict(t=round(self.t,3),x=self.x,y=self.y,heading_deg=deg(self.th),
                      b=self.obs.bl,d=self.obs.br,red_b=self.obs.red_l,red_d=self.obs.red_r,enc=self.obs.enc,
                      phase=self.phase,nx=self.counts[0],ny=self.counts[1],v=(self.wl+self.wr)/2))
        return self.obs

class Abort(Exception):pass
class Controller:
    """Uses measurements, nominal geometry and route selection only."""
    def __init__(self,route,plant,entry_bias=0.,grid_speed=40.,turn_speed=45.,reverse_speed=32.,sensor_forward=F):
        self.sensor_forward=sensor_forward;self.entry_bias=entry_bias;self.grid_speed=grid_speed;self.turn_speed=turn_speed;self.reverse_speed=reverse_speed;self.p=plant;self.side=1 if route=='L' else -1;self.route=route
        self.o=plant.obs;self.events=[];self.retries=0;self.nx=self.ny=0
        self.last_anchor=None;self.music=False;self.gyro_bias=0.;self.offset=0.;self.bias_origin=0.
    def step(self,v,w):
        raw=self.p.step(v,w)
        self.o=replace(raw,gyro=raw.gyro-self.gyro_bias*(raw.t-self.bias_origin))
        return self.o
    def calibrate_gyro(self):
        self.stage('gyro_calibration');samples=[]
        for _ in range(125):
            raw=self.p.step(0,0);samples.append((raw.t,raw.gyro))
        mt=statistics.mean(t for t,g in samples);mg=statistics.mean(g for t,g in samples)
        self.gyro_bias=sum((t-mt)*(g-mg) for t,g in samples)/sum((t-mt)**2 for t,g in samples)
        self.bias_origin=0.
        self.o=replace(raw,gyro=raw.gyro-self.gyro_bias*raw.t)
        self.events.append({'kind':'gyro_calibration','estimated_drift_dps':deg(self.gyro_bias),'t':self.o.t})
    def stage(self,name):self.p.phase=name;self.p.counts=(self.nx,self.ny)
    def stop(self):
        for _ in range(100):
            self.step(0,0)
            if max(abs(self.o.vl),abs(self.o.vr))<1.5:return
        raise Abort('brake_timeout')
    def turn(self,delta,label):
        self.stage(label); self.stop();target=self.o.gyro+delta
        for _ in range(1000):
            e=target-self.o.gyro
            # Estimate angular rate from wheel encoders for damping; gyro gives endpoint.
            rate=(self.o.vr-self.o.vl)/TRACK
            if abs(e)<rad(.12) and abs(rate)<rad(1.0):break
            self.step(0,clamp(4.8*e-.45*rate,-rad(self.turn_speed),rad(self.turn_speed)))
        else:raise Abort('turn_timeout')
        self.stop()
    def move(self,dist,v,label):
        self.stage(label);self.stop()
        ref=self.o.gyro;start=self.o.enc;sign=1 if dist>=0 else -1
        for _ in range(2500):
            rem=(start+dist-self.o.enc)*sign
            if rem<1.0:break
            # slow final movement compensates response lag; straight heading hold only.
            u=sign*min(v,max(10.,rem*5.0))
            self.step(u,clamp(4.5*(ref-self.o.gyro),-rad(35),rad(35)))
        else:raise Abort('move_timeout')
        self.stop()
    @staticmethod
    def inverse_outer(dark):
        # Estimate distance on the outer (white-to-black) flank using the
        # same provisional calibration shape, not the simulator's actual sigma.
        lo,hi=0.,26.
        for _ in range(13):
            mid=(lo+hi)*.5
            if optical(mid) > dark:lo=mid
            else:hi=mid
        return -(lo+hi)*.5
    def trace(self,reverse=False):
        self.stage('reverse_trace' if reverse else 'entry_trace')
        active=(self.side==1)==reverse
        lat=HALF if active else -HALF
        target=math.pi/2+(self.side*math.pi if reverse else 0)
        ref=target-self.offset
        v=-self.reverse_speed if reverse else 145.
        clear=0;seen_black=0;prev_enc=self.o.enc
        # Fit heading offset from response to encoder motion, never from truth:
        # measured cross-line optical position = constant + A cos(offset) + B sin(offset).
        A=B=0.;lastenc=self.o.enc;history=[]
        for k in range(1800):
            o=self.o;dark=(o.bl-o.br) if active else (o.br-o.bl);red=o.red_l or o.red_r
            ds=o.enc-lastenc;lastenc=o.enc
            A+=ds*math.cos(o.gyro);B+=ds*math.sin(o.gyro)
            if not red:clear+=1
            if dark>.10 and not red:seen_black=min(10,seen_black+1)
            if red and seen_black>=2 and (not reverse or clear>=4):
                self.stop();self.events.append({'kind':'red2' if reverse else 'red1','t':self.o.t,
                                  'estimated_heading_offset_deg':deg(self.offset)});return
            if .17<dark<.9 and not red:
                P=self.side*(A+self.sensor_forward*math.cos(o.gyro)-lat*math.sin(o.gyro))
                Q=self.side*(-B-self.sensor_forward*math.sin(o.gyro)-lat*math.cos(o.gyro))
                history.append((P,Q,self.inverse_outer(dark),o.enc))
                # Only use a strong span. Reverse run is short, so give the
                # previous estimate more weight than short noisy observations.
                if k%15==0 and len(history)>20 and abs(history[-1][3]-history[0][3])>(35 if reverse else 55):
                    h=history[-180:]
                    mp=statistics.mean(a for a,b,c,e in h);mq=statistics.mean(b for a,b,c,e in h);mx=statistics.mean(c for a,b,c,e in h)
                    candidates=[rad(j*.25) for j in range(-32,33)]
                    best=min(candidates,key=lambda z:sum(((a-mp)*math.cos(z)+(b-mq)*math.sin(z)-(c-mx))**2 for a,b,c,e in h))
                    alpha=.13 if reverse else .45
                    self.offset=(1-alpha)*self.offset+alpha*best
                    ref=target-self.offset
            # Error from outer branch, relative target (edge at approximately -10 mm).
            err=clamp(self.inverse_outer(clamp(dark,.015,.98))+10.,-9.,9.)
            if red:err=0.
            w=self.side*.034*err-3.9*(o.gyro-ref)
            speed=v if dark>.14 or reverse else 75.
            self.step(speed,clamp(w,-rad(70),rad(70)))
            if abs(self.o.enc-prev_enc)>(350 if reverse else 620):break
        self.stop();raise Abort('red2_not_seen' if reverse else 'red1_not_seen')
    @staticmethod
    def peak(samples):
        # Baseline-independent centre-of-pulse estimate in encoder distance.
        # Full pulse must be observed (white -> black -> white). Weighted central
        # portion reduces saturation sensitivity. No true pose / coordinate access.
        vals=[p[2] for p in samples];lo=min(vals);hi=max(vals)
        # A colored marker may graze a pulse edge; reject only strong contamination.
        if any(len(p)>3 and p[3] is not None and p[2]>lo+.75*(hi-lo) for p in samples):raise Abort('colored_crossing')
        thresh=lo+.48*(hi-lo)
        chosen=[p for p in samples if p[2]>thresh]
        if len(chosen)<3 or hi-lo<.40:raise Abort('weak_pulse')
        wt=[max(0.,p[2]-thresh) for p in chosen];total=sum(wt)
        s=sum(p[1]*w for p,w in zip(chosen,wt))/total
        tp=sum(p[0]*w for p,w in zip(chosen,wt))/total
        width=chosen[-1][1]-chosen[0][1]
        if not 7<width<44:raise Abort('pulse_width')
        return s,tp,width
    def crossing(self,budget,speed,axis,num):
        """Detect one physical line, then retry same line until acceptable.
        Relative encoder windows stop missing-line excursions and double counts.
        """
        for attempt in range(5):
            self.stage(f'{axis}{num}_measure'+('_retry' if attempt else ''))
            self.stop();ref=self.o.gyro
            start=self.o.enc
            states=[0,0]; pulses=[[],[]]; whites=[0,0]
            # local white rolling endpoint, used to tolerate modest ambient changes.
            baseline=[self.o.bl,self.o.br]
            speed_local=speed
            min_gate=27. if attempt else (260. if axis=='x' and num==1 else 85. if axis=='y' and num==1 else 155.)
            for _ in range(2000):
                o=self.step(speed_local,clamp(5.0*(ref-self.o.gyro),-rad(30),rad(30)))
                for j,(val,col) in enumerate(((o.bl,o.col_l),(o.br,o.col_r))):
                    # Require white to arm each sensor. Freeze baseline during pulse.
                    if states[j]==0:
                        if val<.24 and col is None:
                            whites[j]+=1;baseline[j]=.9*baseline[j]+.1*val
                        dark=val-baseline[j]
                        if whites[j]>=4 and dark>.26 and col is None and o.enc-start>=min_gate:
                            states[j]=1;pulses[j]=[(o.t,o.enc,baseline[j]),(o.t,o.enc,val)]
                    elif states[j]==1:
                        pulses[j].append((o.t,o.enc,val,col))
                        if val-baseline[j]<.14:states[j]=2
                if all(k==2 for k in states):break
                if abs(o.gyro-ref)>rad(4.0):raise Abort('heading_changed_during_measure')
                if o.enc-start>budget:raise Abort('line_not_seen_'+axis+str(num)+f'_{states[0]}{states[1]}')
            else:raise Abort('cross_timeout')
            a=self.peak(pulses[0]);b=self.peak(pulses[1]);centre=(a[0]+b[0])/2
            angle=math.atan((b[0]-a[0])/(HALF*2))
            # Crossing centre is a sensor anchor, not axle position.
            self.stop();advance=self.o.enc-centre
            if abs(angle)>rad(22):raise Abort('angle_unreliable')
            ex={'kind':'cross','axis':axis,'index':num,'attempt':attempt,'t':self.o.t,
                'delta_t_ms':round((b[1]-a[1])*1000,2),'correction_deg':deg(angle),
                'encoder_advance_after_peak_mm':advance,'width_b_mm':a[2],'width_d_mm':b[2],
                'accepted':abs(angle)<=rad(.7)}
            self.events.append(ex)
            if ex['accepted']:
                self.last_anchor=centre
                if axis=='x':self.nx+=1
                else:self.ny+=1
                self.p.counts=(self.nx,self.ny)
                return
            # Back up past the peak by enough for a complete new measurement.
            # Use local encoder distance, never truth. One retry consumes no line count.
            self.retries+=1
            self.move(-(advance+65.),self.grid_speed,f'{axis}{num}_back')
            self.turn(angle*.95,f'{axis}{num}_align')
            budget=150.
        raise Abort('retry_limit_'+axis+str(num))
    def centre_from_anchor(self,label):
        # Last accepted sensor peak: axle was nominally F before the line.
        # Stop at half a nominal cell inside, relative to that observation.
        if self.last_anchor is None:raise Abort('missing_anchor')
        back=(self.o.enc-self.last_anchor)+PITCH/2-self.sensor_forward
        if not 30<back<220:raise Abort('invalid_back_distance')
        self.move(-back,self.grid_speed,label)
    def run(self):
        try:
            self.calibrate_gyro();self.trace();self.turn(self.side*math.pi,'pivot180');self.trace(reverse=True)
            self.turn(self.side*math.pi/2,'pivot90_grid')
            if self.entry_bias:self.turn(self.side*rad(self.entry_bias),'entry_clearance_bias')
            for i in range(1,5):self.crossing(600. if i==1 else 390.,self.grid_speed,'x',i)
            self.centre_from_anchor('back_into_goal_column');self.turn(self.side*math.pi/2,'pivot90_goal')
            for i in range(1,4):self.crossing(315. if i==1 else 390.,self.grid_speed,'y',i)
            self.centre_from_anchor('back_into_goal');self.stop()
            # The controller can confirm stopped and anchored positions, not access truth footprint.
            self.stage('music');self.music=True
            for _ in range(50):self.step(0,0)
            return 'complete'
        except Abort as ex:
            self.stage('failed');self.stop()
            return str(ex)

def simulate(route,case,logged=False,entry_bias=0.,grid_speed=40.,turn_speed=45.,reverse_speed=32.,controller_forward=None):
    field=Field(route,case.sensor_forward);p=Plant(field,case,logged);c=Controller(route,p,entry_bias,grid_speed,turn_speed,reverse_speed,case.sensor_forward if controller_forward is None else controller_forward);reason=c.run()
    margin,dist=field.goal_result(p.x,p.y,p.th)
    success=(reason=='complete' and margin>=0 and not p.outside and c.nx==4 and c.ny==3 and c.music)
    return dict(route=route,case=asdict(case),success=success,reason=reason,time_s=p.t,
                nx=c.nx,ny=c.ny,music=c.music,retries=c.retries,goal_margin_mm=margin,
                goal_center_error_mm=dist,goal_heading_error_deg=deg(wrap(p.th-math.pi/2)),
                outline_outside=p.outside,first_outside=p.first_outside,events=c.events,log=p.log)

def matrix(group):
    if group=='nominal':return [Case(noise=0,gyro_noise=0),Case(name='small_noise')]
    result=[]
    profiles=list(CAL)
    # Deterministic historical endpoint combinations and hypothetical mild disturbances.
    for i,prof in enumerate(profiles):
        for name,lat,ang,shift,diff,gain,wl,wr,drift in [
          ('nominal',0,0,0,0,1,1,1,0),('offset_m4_hm3',-4,-3,0,0,1,1,1,0),
          ('offset_p4_hp3',4,3,0,0,1,1,1,0),('light_plus',-2,2,2,.7,1.02,1.0045,.9955,.12),
          ('light_minus',2,-2,-2,-.7,.98,.9955,1.0045,-.12),
          ('gyro_pos',0,0,1,.4,1,1,1,.30),('gyro_neg',0,0,-1,-.4,1,1,1,-.30)]:
            result.append(Case(name=name,profile=prof,start_lateral=lat,start_heading=ang,white_shift=shift,
                            diff_shift=diff,gain=gain,wheel_l=wl,wheel_r=wr,gyro_drift=drift,noise=.35,seed=i*19+len(result)+1))
    if group=='stress':
        r=random.Random(2049)
        for i in range(60):
            common=r.uniform(.97,1.03);diff=r.uniform(-.009,.009)
            result.append(Case(name='stress_'+str(i),profile=profiles[i%6],
                      start_lateral=r.uniform(-8,8),start_heading=r.uniform(-6,6),
                      white_shift=r.uniform(-4,4),diff_shift=r.uniform(-1.2,1.2),gain=r.uniform(.94,1.06),
                      wheel_l=common+diff,wheel_r=common-diff,track_scale=r.uniform(.98,1.02),
                      gyro_drift=r.uniform(-.3,.3),noise=.6,sigma=r.uniform(2.5,4.5),
                      sensor_lag=r.uniform(.005,.025),slip=r.uniform(0,.12),seed=4000+i))
    return result

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--matrix',choices=['nominal','mild','stress'],default='nominal')
    ap.add_argument('--output',type=Path,default=HERE/'out');ap.add_argument('--log',action='store_true');ap.add_argument('--entry-bias',type=float,default=0.);ap.add_argument('--grid-speed',type=float,default=40.);ap.add_argument('--turn-speed',type=float,default=45.);ap.add_argument('--reverse-speed',type=float,default=32.);ap.add_argument('--sensor-forward',type=float,default=35.);ap.add_argument('--controller-forward',type=float,default=None);args=ap.parse_args()
    args.output.mkdir(parents=True,exist_ok=True);rows=[]
    for route in ('L','R'):
        for i,case in enumerate(matrix(args.matrix)):
            case=replace(case,sensor_forward=args.sensor_forward)
            z=simulate(route,case,logged=args.log or i==0,entry_bias=args.entry_bias,grid_speed=args.grid_speed,turn_speed=args.turn_speed,reverse_speed=args.reverse_speed,controller_forward=args.controller_forward)
            if z['log'] is not None:
                (args.output/f'{route}_{i:03d}_trajectory.json').write_text(json.dumps(z.pop('log'),ensure_ascii=False))
            else:z.pop('log')
            rows.append(z)
            if i==0 or (i+1)%14==0:print(route,i+1,z['reason'],z['nx'],z['ny'],round(z['goal_margin_mm'],1),flush=True)
    summary={}
    for route in ('L','R'):
        zs=[z for z in rows if z['route']==route]
        ok=[z for z in zs if z['success']]
        summary[route]={'pass':len(ok),'total':len(zs),'completed':sum(z['music'] for z in zs),
                        'false_success':sum(z['music'] and not z['success'] for z in zs),
                        'failures':dict(Counter(z['reason'] if z['reason']!='complete' else 'footprint_or_boundary' for z in zs if not z['success'])),
                        'median_s':statistics.median(z['time_s'] for z in ok) if ok else None,
                        'min_margin_mm':min((z['goal_margin_mm'] for z in ok),default=None),
                        'max_retries':max(z['retries'] for z in zs)}
    out={'matrix':args.matrix,'entry_bias_deg':args.entry_bias,'grid_speed_mm_s':args.grid_speed,'turn_speed_deg_s':args.turn_speed,'reverse_speed_mm_s':args.reverse_speed,'sensor_forward_mm':args.sensor_forward,'controller_forward_mm':args.controller_forward if args.controller_forward is not None else args.sensor_forward,'summary':summary,'cases':rows}
    (args.output/'results.json').write_text(json.dumps(out,indent=2,ensure_ascii=False))
    print(json.dumps(summary,indent=2),flush=True)
if __name__=='__main__':main()
