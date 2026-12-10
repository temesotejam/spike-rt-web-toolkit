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
    def step(self,b,d,yaw_rate,v,dt,speed):
        self.heading+=yaw_rate*dt
        contrast=(d-b)/100
        visible=min(b,d)<85
        if visible:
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
            self.lost=0.
        else:
            if self.lost==0:
                self.direction=self.last_side or (1 if self.offset>0 else -1)
            self.lost+=dt
            self.offset=self.direction*max(25,abs(self.offset))
        error=self.offset-self.target
        if self.lost:
            omega=self.direction*1.7
            forward=min(speed,45)
            if self.lost>3: return 0.,0.
        else:
            omega=max(-2.5,min(2.5,.065*error-.25*yaw_rate))
            forward=speed/(1+abs(omega)*1.2)
        self.last_b,self.last_d=b,d
        return forward-72*omega,forward+72*omega
