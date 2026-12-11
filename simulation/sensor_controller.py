"""History-based line offset control; left-positive lateral coordinate."""
import math
class Controller:
    def __init__(self,target=0):
        self.target=target
        self.offset=target
        self.heading=0.
        self.last_side=0
        self.last_b=self.last_d=100.
        self.lost=0.
        self.direction=0
        self.rejoin=0.
        self.stopped=False
        self.loss_heading=0.
        self.visible_count=0
        self.sweep_reverse=False
    def step(self,b,d,yaw_rate,v,dt,speed):
        if self.stopped: return 0.,0.
        self.heading+=yaw_rate*dt
        contrast=(d-b)/100
        visible=min(b,d)<85
        self.visible_count=self.visible_count+1 if visible else 0
        if visible and (self.lost==0 or self.visible_count>=3):
            if abs(contrast)>.12:
                self.last_side=1 if contrast>0 else -1
            # Single dark sensor: infer line near that sensor, with a
            # continuous correction from its reflectance gradient.
            if contrast<-.12: observed=-20+(50-d)*.18
            elif contrast>.12: observed=20-(50-b)*.18
            else: observed=0.
            # Correct sign: darker right sensor puts line to the right.
            if contrast<-.12: observed=-20-(d-50)*.18
            self.offset+=.35*(observed-self.offset)
            self.heading*=.96
            if self.lost>0: self.rejoin=.35
            self.lost=0.
        else:
            if self.lost==0:
                self.direction=self.last_side or (1 if self.offset>0 else -1)
                self.loss_heading=0.
                self.sweep_reverse=False
            self.lost+=dt
            self.loss_heading+=yaw_rate*dt
            self.offset=self.direction*max(25,abs(self.offset))
        error=self.offset-self.target
        if self.lost:
            # Limit forward drift during uncertain recovery; sweep back if the first search fails.
            if self.direction*self.loss_heading>=1.65 or self.lost>=1.6:
                self.sweep_reverse=True
            omega=self.direction*(-1.7 if self.sweep_reverse else 1.7)
            forward=min(speed,30 if self.lost<1.2 else 0)
            if self.lost>4: self.stopped=True; return 0.,0.
        else:
            omega=max(-2.5,min(2.5,.065*error-.25*yaw_rate))
            forward=speed/(1+abs(omega)*1.2)
            if self.rejoin>0:
                forward=min(forward,60+(speed-60)*(1-self.rejoin/.35))
                self.rejoin=max(0.,self.rejoin-dt)
        self.last_b,self.last_d=b,d
        return forward-72*omega,forward+72*omega
